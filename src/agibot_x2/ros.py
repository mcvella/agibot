"""Shared ROS 2 access for the X2 models.

The X2's AimDK is a set of ROS 2 topics and services (``aimdk_msgs``). The
module makes one ``rclpy`` node per process, spins it in a background thread,
and keeps the latest message of every topic a component subscribes to.

``rclpy`` and ``aimdk_msgs`` are imported on first use, so the G2 models still
load on robots without ROS. Tests swap in a fake with :func:`reset_for_tests`.
"""

import asyncio
import importlib
import os
import sys
import threading
import time
from typing import Any, Callable, Dict, List, Optional, Tuple

from viam.logging import getLogger

from . import stdout_limit
from .latest_messages import LatestMessages

LOGGER = getLogger(__name__)

NODE_NAME = "viam_agibot_x2"


class RosUnavailableError(RuntimeError):
    pass


class RclpyBackend:
    """The real backend: one rclpy node spun by a multi-threaded executor."""

    def __init__(self):
        try:
            import rclpy
            from rclpy.executors import MultiThreadedExecutor
            from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        except ImportError as e:
            raise RosUnavailableError(
                f"cannot import rclpy: {e}. The X2 models need ROS 2 Humble and the AimDK workspace "
                "sourced; run viam-server in the aimdk-dev container or on a PC set up for the AimDK (see the README)."
            ) from e
        self._rclpy = rclpy
        # A request passes between several threads here (gRPC, the event loop, a worker, the ROS
        # executors), and a Python thread that wants to run waits out the switch interval before the
        # running one is made to yield. At the default 5 ms a call for a few bytes took about 80 ms.
        interval_ms = float(os.environ.get("AIMDK_SWITCH_INTERVAL_MS", "0.5"))
        if interval_ms > 0:
            sys.setswitchinterval(interval_ms / 1000.0)
        # before the first participant exists, since the DDS library starts printing with it
        if stdout_limit.limit_stdout():
            LOGGER.info("repeated lines on stdout are held back to a few a minute; set AIMDK_STDOUT=all to see them all")
            if sys.platform.startswith("linux") and stdout_limit.pipe_bytes < stdout_limit.PIPE_SIZE:
                LOGGER.warning(
                    "the stdout pipe holds %d KiB, not %d: Linux would not grow it (fs.pipe-max-size, or this "
                    "user's pipe memory). The limiter reads it more often instead; if the module's memory grows "
                    "while the DDS library floods stdout, this is why",
                    stdout_limit.pipe_bytes // 1024,
                    stdout_limit.PIPE_SIZE // 1024,
                )
        node_name = os.environ.get("AIMDK_NODE_NAME", NODE_NAME)
        # From X2 firmware v1.2 PC1 runs a Fast DDS discovery server and its nodes only
        # discover through it (ROS_DISCOVERY_SERVER), while PC2's sensor apps (cameras,
        # lidar) may still use multicast discovery. A participant can't do both, so with
        # ROS_DISCOVERY_SERVER set the module also makes a second node in its own context
        # without it, subscribes on both, and publishes and calls services on the first.
        # Fast DDS reads ROS_DISCOVERY_SERVER when each participant is created.
        self._local_node = None
        server = os.environ.get("ROS_DISCOVERY_SERVER", "")
        if server and os.environ.get("AIMDK_LOCAL_DISCOVERY", "1") != "0":
            from rclpy.context import Context

            os.environ.pop("ROS_DISCOVERY_SERVER", None)
            try:
                ctx = Context()
                rclpy.init(args=[], context=ctx)
                self._local_node = rclpy.create_node(node_name + "_local", context=ctx)
            except Exception as e:  # noqa: BLE001 - the discovery-server node still works
                LOGGER.warning("could not make the local-discovery ROS node: %s", e)
            finally:
                os.environ["ROS_DISCOVERY_SERVER"] = server
        if not rclpy.ok():
            rclpy.init(args=[])
        self.node = rclpy.create_node(node_name)
        # Sensor-data QoS (best effort, volatile) is compatible with every AimDK publisher,
        # whether it publishes reliable or best effort, volatile or transient local.
        self._sub_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self._lock = threading.Lock()
        self._latest = LatestMessages()
        self._types: Dict[str, Any] = {}
        # AIMDK_SUBSCRIPTIONS=callback goes back to a callback and a Python object for every message
        self._on_demand = os.environ.get("AIMDK_SUBSCRIPTIONS", "on_demand") != "callback"
        from rclpy.serialization import deserialize_message

        self._deserialize = deserialize_message
        # Subscriptions live on nodes that no executor spins, one beside each spun node. The
        # middleware keeps the newest message of each (history depth 1) and latest() takes it when
        # a component asks. An executor that ran a callback for each message kept the interpreter
        # busy enough that every call to the module waited its turn behind it.
        self._readers: list = []
        if self._on_demand:
            self._readers.append(rclpy.create_node(node_name + "_reader"))
            if self._local_node is not None:
                self._readers.append(rclpy.create_node(node_name + "_local_reader", context=self._local_node.context))
        self._take_locks: Dict[str, threading.Lock] = {}
        self._subs: Dict[str, Any] = {}
        self._pubs: Dict[str, Any] = {}
        self._clients: Dict[str, Any] = {}
        self._executor = MultiThreadedExecutor(num_threads=4)
        self._executor.add_node(self.node)
        self._thread = threading.Thread(target=self._spin, args=(self._executor,), name="aimdk-ros", daemon=True)
        self._thread.start()
        if self._local_node is not None:
            local_exec = MultiThreadedExecutor(num_threads=2, context=self._local_node.context)
            local_exec.add_node(self._local_node)
            self._local_executor = local_exec
            threading.Thread(target=self._spin, args=(local_exec,), name="aimdk-ros-local", daemon=True).start()
            LOGGER.info("ROS discovery: %s for PC1, plus local multicast discovery", server)

    def _nodes(self) -> list:
        return [self.node] + ([self._local_node] if self._local_node is not None else [])

    @staticmethod
    def _spin(executor: Any) -> None:
        try:
            executor.spin()
        except Exception as e:  # noqa: BLE001 - log and let the module keep serving
            LOGGER.error("ROS executor stopped: %s", e)

    @staticmethod
    def resolve(type_name: str) -> Any:
        """``"aimdk_msgs/msg/McCommonState"`` -> the message class."""
        pkg, kind, name = type_name.split("/")
        return getattr(importlib.import_module(f"{pkg}.{kind}"), name)

    def new(self, type_name: str) -> Any:
        if type_name.endswith(".Request"):
            return self.resolve(type_name[: -len(".Request")]).Request()
        return self.resolve(type_name)()

    def subscribe(self, topic: str, type_name: str) -> None:
        with self._lock:
            if topic in self._subs:
                return
            LOGGER.info("subscribing to %s", topic)
            cls = self.resolve(type_name)
            self._types[topic] = cls
            self._take_locks[topic] = threading.Lock()
            subs = []
            if self._on_demand:
                for node in self._readers:
                    # the callback never runs, since nothing spins these nodes
                    subs.append(node.create_subscription(cls, topic, lambda _msg: None, self._sub_qos, raw=True))
            else:
                for node in self._nodes():

                    def store(msg: Any, topic: str = topic, source: str = node.get_name()) -> None:
                        self._latest.store(topic, msg, time.monotonic(), source, decoded=True)

                    subs.append(node.create_subscription(cls, topic, store, self._sub_qos))
            self._subs[topic] = subs

    def _take(self, topic: str) -> None:
        """Move whatever has arrived on ``topic`` since the last call into the store."""
        newest = None
        with self._take_locks[topic]:
            for sub in self._subs[topic]:
                with sub.handle:
                    got = sub.handle.take_message(sub.msg_type, True)
                if got is None:
                    continue
                raw, info = got
                received = int(info.get("received_timestamp", 0) or 0)
                if newest is None or received > newest[1]:
                    newest = (raw, received, sub.handle.get_logger_name())
            if newest is None:
                return
            raw, received, source = newest
            # callers measure age on the monotonic clock, and the middleware stamps arrival on the wall clock
            age = max(0.0, time.time() - received / 1e9) if received else 0.0
            self._latest.store(topic, raw, time.monotonic() - age, source)

    def stream(self, topic: str, type_name: str, depth: int) -> "Stream":
        """Every message on ``topic``, kept until :meth:`Stream.take_all` (up to ``depth``).

        For a consumer that needs each message and not only the newest (lidar-inertial
        odometry needs every IMU sample). The subscriptions are on nodes no executor spins,
        like the on-demand readers: no Python runs per message, and a reader takes them in
        bulk. One per discovery context, so a topic is seen wherever it is published.
        """
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

        with self._lock:
            if not hasattr(self, "_stream_nodes"):
                name = os.environ.get("AIMDK_NODE_NAME", NODE_NAME)
                nodes = [self._rclpy.create_node(name + "_stream")]
                if self._local_node is not None:
                    nodes.append(self._rclpy.create_node(name + "_local_stream", context=self._local_node.context))
                self._stream_nodes = nodes
            nodes = list(self._stream_nodes)
        cls = self.resolve(type_name)
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=int(depth),
        )
        subs = [node.create_subscription(cls, topic, lambda _msg: None, qos, raw=True) for node in nodes]
        LOGGER.info("streaming %s (keeping up to %d messages)", topic, depth)
        return Stream(topic, cls, subs, self._deserialize)

    def latest(self, topic: str) -> Optional[Tuple[Any, float]]:
        cls = self._types.get(topic)
        if cls is None:
            return None
        if self._on_demand:
            self._take(topic)
        return self._latest.latest(topic, lambda raw: self._deserialize(raw, cls))

    def stats(self) -> Dict[str, Any]:
        return self._latest.stats(time.monotonic())

    def measure(self, seconds: float) -> Dict[str, Any]:
        """Count every message on the subscribed topics for ``seconds`` and give each topic's rate.

        This puts a counting callback on each topic for the time it runs, which is the cost that
        taking on demand avoids, so it is for looking at a robot and not for leaving on.
        """
        with self._lock:
            topics = dict(self._types)
        counts: Dict[str, Dict[str, list]] = {t: {} for t in topics}
        subs = []
        for topic, cls in topics.items():
            for node in self._nodes():
                tally = counts[topic].setdefault(node.get_name(), [0, 0])

                def count(raw: Any, tally: list = tally) -> None:
                    tally[0] += 1
                    tally[1] += len(raw)

                subs.append((node, node.create_subscription(cls, topic, count, self._sub_qos, raw=True)))
        start = time.monotonic()
        time.sleep(seconds)
        elapsed = time.monotonic() - start
        for node, sub in subs:
            node.destroy_subscription(sub)
        out: Dict[str, Any] = {}
        for topic, by_node in counts.items():
            best = max(by_node.values(), key=lambda v: v[0], default=[0, 0])
            out[topic] = {
                "per_s": round(best[0] / elapsed, 1),
                "mean_bytes": round(best[1] / best[0]) if best[0] else 0,
                "per_s_by_node": {name: round(v[0] / elapsed, 1) for name, v in by_node.items()},
            }
        return out

    def publish(self, topic: str, type_name: str, msg: Any) -> None:
        with self._lock:
            pub = self._pubs.get(topic)
            if pub is None:
                pub = self.node.create_publisher(self.resolve(type_name), topic, 10)
                self._pubs[topic] = pub
        pub.publish(msg)

    def graph(self) -> Dict[str, Any]:
        """Topics, services and nodes this node can see; needs no aimdk_msgs."""
        topics: Dict[str, Any] = {}
        services: Dict[str, Any] = {}
        nodes = set()
        for node in self._nodes():
            for name, types in node.get_topic_names_and_types():
                topics[name] = sorted(set(topics.get(name, [])) | set(types))
            for name, types in node.get_service_names_and_types():
                services[name] = sorted(set(services.get(name, [])) | set(types))
            nodes.update(f"{ns.rstrip('/')}/{n}" for n, ns in node.get_node_names_and_namespaces())
        return {"topics": topics, "services": services, "nodes": sorted(nodes)}

    def stamp(self, header: Any) -> None:
        header.stamp = self.node.get_clock().now().to_msg()

    def call(self, service: str, type_name: str, request: Any, attempts: int, attempt_timeout: float) -> Any:
        with self._lock:
            client = self._clients.get(service)
            if client is None:
                client = self.node.create_client(self.resolve(type_name), service)
                self._clients[service] = client
        if not client.wait_for_service(timeout_sec=max(2.0, attempt_timeout)):
            raise TimeoutError(f"service {service} is not available")
        # Cross-host ROS services drop requests, so retry like the AimDK examples do.
        for _ in range(attempts):
            _stamp_request(self, request)
            done = threading.Event()
            future = client.call_async(request)
            future.add_done_callback(lambda _f, ev=done: ev.set())
            if done.wait(attempt_timeout):
                return future.result()
            future.cancel()
        raise TimeoutError(f"no answer from {service} after {attempts} tries")


class Stream:
    """A topic's messages as they arrived, taken in bulk (see ``RclpyBackend.stream``)."""

    def __init__(self, topic: str, cls: Any, subs: list, deserialize: Callable[[Any, Any], Any]):
        self.topic = topic
        self._cls = cls
        self._subs = subs
        self._deserialize = deserialize
        self._lock = threading.Lock()

    def take_all(self, limit: int = 10000) -> List[Tuple[Any, float]]:
        """``(message, wall-clock arrival seconds)`` for every message since the last call, oldest first."""
        out: List[Tuple[Any, float]] = []
        sources = 0
        with self._lock:
            for sub in self._subs:
                before = len(out)
                while len(out) < limit:
                    with sub.handle:
                        got = sub.handle.take_message(sub.msg_type, True)
                    if got is None:
                        break
                    raw, info = got
                    received = int(info.get("received_timestamp", 0) or 0) / 1e9
                    out.append((self._deserialize(raw, self._cls), received))
                sources += len(out) > before
        # One subscription hands its messages over in the order they came. Only messages from
        # two are put in order by arrival time, which is the wall clock: a step of it would
        # reorder them.
        if sources > 1:
            out.sort(key=lambda m: m[1])
        return out


def _stamp_request(backend: Any, request: Any) -> None:
    for path in (("request", "header"), ("header",)):
        obj = request
        try:
            for p in path:
                obj = getattr(obj, p)
            backend.stamp(obj)
            return
        except AttributeError:
            continue


_lock = threading.Lock()
_backend: Any = None


def backend() -> Any:
    global _backend
    with _lock:
        if _backend is None:
            _backend = RclpyBackend()
        return _backend


def reset_for_tests(fake: Any = None) -> None:
    global _backend
    with _lock:
        _backend = fake


def new(type_name: str) -> Any:
    return backend().new(type_name)


def environment() -> Dict[str, Any]:
    """What the module process sees of ROS and the AimDK, for diagnosing setup."""
    keys = (
        "ROS_DISTRO",
        "ROS_DOMAIN_ID",
        "RMW_IMPLEMENTATION",
        "CYCLONEDDS_URI",
        "FASTRTPS_DEFAULT_PROFILES_FILE",
        "ROS_LOCALHOST_ONLY",
        "ROS_DISCOVERY_SERVER",
        "AMENT_PREFIX_PATH",
        "AIMDK_SETUP_FOUND",
        "AIMDK_SETUP_CANDIDATES",
        "HOME",
        "USER",
    )
    env: Dict[str, Any] = {k: os.environ.get(k, "") for k in keys}
    try:
        importlib.import_module("aimdk_msgs.msg")
        env["aimdk_msgs"] = "importable"
    except ImportError as e:
        env["aimdk_msgs"] = f"not importable: {e}"
    return env


def stats() -> Dict[str, Any]:
    """What components have read of each subscribed topic, see LatestMessages.stats. Empty for a backend that doesn't count."""
    fn = getattr(backend(), "stats", None)
    return fn() if callable(fn) else {}


def measure(seconds: float) -> Dict[str, Any]:
    """Each subscribed topic's real message rate, counted for ``seconds`` (blocking). Empty for a backend that can't."""
    fn = getattr(backend(), "measure", None)
    return fn(seconds) if callable(fn) else {}


def publish(topic: str, type_name: str, msg: Any) -> None:
    backend().publish(topic, type_name, msg)


def stream(topic: str, type_name: str, depth: int = 100) -> Any:
    """Every message on ``topic`` until taken (``.take_all()``), not only the newest."""
    return backend().stream(topic, type_name, depth)


def stamp(header: Any) -> None:
    """Set header.stamp to now. Motion control drops commands whose stamp is too old,
    which includes a zero stamp, so every command stream must carry the current time."""
    backend().stamp(header)


def peek(topic: str, type_name: str, max_age: Optional[float] = None) -> Optional[Any]:
    """The latest message on ``topic`` without waiting, or None. Subscribes on first use."""
    b = backend()
    b.subscribe(topic, type_name)
    got = b.latest(topic)
    if got is None:
        return None
    msg, at = got
    if max_age is not None and time.monotonic() - at > max_age:
        return None
    return msg


def wait_latest(topic: str, type_name: str, timeout: float = 2.0, max_age: Optional[float] = None) -> Any:
    """The latest message on ``topic``, waiting up to ``timeout`` seconds for one (blocking)."""
    deadline = time.monotonic() + timeout
    while True:
        msg = peek(topic, type_name, max_age)
        if msg is not None:
            return msg
        if time.monotonic() >= deadline:
            age = "" if max_age is None else f" newer than {max_age:.1f}s"
            raise TimeoutError(f"no message{age} on {topic} within {timeout:.1f}s; is the robot publishing it?")
        time.sleep(0.02)


async def latest(topic: str, type_name: str, timeout: float = 2.0, max_age: Optional[float] = None) -> Any:
    msg = peek(topic, type_name, max_age)
    if msg is not None:
        return msg
    return await asyncio.to_thread(wait_latest, topic, type_name, timeout, max_age)


def call_sync(service: str, type_name: str, build: Callable[[Any], None], attempts: int = 8, attempt_timeout: float = 0.5) -> Any:
    b = backend()
    req = b.new(type_name + ".Request")
    build(req)
    return b.call(service, type_name, req, attempts, attempt_timeout)


async def call(service: str, type_name: str, build: Callable[[Any], None], attempts: int = 8, attempt_timeout: float = 0.5) -> Any:
    return await asyncio.to_thread(call_sync, service, type_name, build, attempts, attempt_timeout)


def to_plain(obj: Any, depth: int = 0) -> Any:
    """Convert a ROS message into JSON-friendly values."""
    if depth > 8:
        return str(obj)
    if obj is None or isinstance(obj, (bool, int, float, str)):
        return obj
    if isinstance(obj, (bytes, bytearray)):
        return f"<{len(obj)} bytes>"
    if isinstance(obj, dict):
        return {str(k): to_plain(v, depth + 1) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)) or type(obj).__name__ in ("array", "ndarray"):
        return [to_plain(v, depth + 1) for v in list(obj)]
    fields = getattr(obj, "get_fields_and_field_types", None)
    names = list(fields().keys()) if callable(fields) else [k for k in vars(obj) if not k.startswith("_")]
    return {n: to_plain(getattr(obj, n, None), depth + 1) for n in names}
