"""An in-memory stand-in for the ROS backend in ``agibot_x2.ros``, with a tiny simulated X2.

Messages are :class:`Bag` objects that grow attributes on first access, like
the nested default fields of real ROS messages.
"""

import threading
import time
from types import SimpleNamespace

from agibot_x2 import aimdk


class Bag(SimpleNamespace):
    def __getattr__(self, name):
        if name.startswith("__"):
            raise AttributeError(name)
        value = Bag()
        setattr(self, name, value)
        return value


def joint_state_array(names, positions, state=0):
    return Bag(
        state=Bag(value=state),
        joints=[Bag(name=n, position=p, velocity=0.0, effort=0.0, error_code=0) for n, p in zip(names, positions)],
    )


def common_state(mode):
    return Bag(
        action_info=Bag(action_desc=mode, status=Bag(value=0)),
        fsm_state=Bag(current_state=2),
        body_status=Bag(value=1),
        speed_status=Bag(speed_mode=Bag(value=1)),
        input_source=Bag(name=""),
    )


class FakeStream:
    """Messages pushed by a test, taken in bulk like ``ros.Stream``; the oldest beyond ``depth`` are lost."""

    def __init__(self, topic, depth):
        self.topic = topic
        self.depth = depth
        self.pending = []
        self.lock = threading.Lock()

    def push(self, msg, received=None):
        with self.lock:
            self.pending.append((msg, time.time() if received is None else received))
            del self.pending[: max(0, len(self.pending) - self.depth)]

    def take_all(self, limit=10000):
        with self.lock:
            out, self.pending = self.pending[:limit], self.pending[limit:]
        return out


class FakeRos:
    def __init__(self):
        self.lock = threading.Lock()
        self.messages = {}
        self.subscribed = set()
        self.streams = {}
        self.published = []
        self.calls = []
        self.services = {}
        # Simulated robot
        self.mode = "STAND_DEFAULT"
        self.track = True  # joints follow upper body commands
        self.holding = False  # a claw closing past 0.3 stalls on an object
        self.registered_sources = set()
        self.joints = {name: 0.0 for names in aimdk.GROUP_JOINTS.values() for name in names}
        self.claws = {"left": 1.0, "right": 1.0}
        self.services[aimdk.SRV_SET_ACTION[0]] = self._set_action
        self.services[aimdk.SRV_GET_ACTION[0]] = lambda req: Bag(info=Bag(action_desc=self.mode, status=Bag(value=0)))
        self.services[aimdk.SRV_SET_INPUT[0]] = self._set_input
        self.agent_run_mode = "normal"
        self.services[aimdk.SRV_SET_AGENT[0]] = self._set_agent
        self._refresh()

    # --- simulated robot ---

    def _refresh(self):
        for group, names in aimdk.GROUP_JOINTS.items():
            self.messages[aimdk.state_topic(group)] = joint_state_array(names, [self.joints[n] for n in names])
        self.messages[aimdk.COMMON_STATE_TOPIC] = common_state(self.mode)
        hands = {}
        for side, pos in self.claws.items():
            state = 2 if (self.holding and pos < 0.3) else 0
            hands[f"{side}_hands"] = [Bag(name="claw", position=pos, velocity=0.0, effort=0.0, state=state, faultcode=0)]
        self.messages[aimdk.HAND_STATE_TOPIC] = Bag(**hands)

    def set_joints(self, **positions):
        with self.lock:
            self.joints.update(positions)
            self._refresh()

    def set_mode(self, mode):
        with self.lock:
            self.mode = mode
            self._refresh()

    def _set_action(self, req):
        mode = req.command.action_desc
        if mode not in aimdk.MODES:
            return Bag(response=Bag(header=Bag(code=3), status=Bag(value=0)))
        self.set_mode(mode)
        return Bag(response=Bag(header=Bag(code=0), status=Bag(value=1)))

    def _set_input(self, req):
        name = req.input_source.name
        if req.action.value == 1001:
            if name in self.registered_sources:
                return Bag(response=Bag(header=Bag(code=1)))
            self.registered_sources.add(name)
        return Bag(response=Bag(header=Bag(code=0)))

    def _set_agent(self, req):
        # Like the X2's voice agent: code 0, CommonState SUCCESS and a message.
        for prop in req.contents.properties:
            if prop.key.value == aimdk.AGENT_PROPERTY_RUN_MODE:
                if prop.value not in aimdk.AGENT_RUN_MODES:
                    return Bag(header=Bag(header=Bag(code=0), status=Bag(value=2), message="Invalid run mode"))
                self.agent_run_mode = prop.value
        return Bag(header=Bag(header=Bag(code=0), status=Bag(value=1), message="Set run mode successfully"))

    def published_on(self, topic):
        with self.lock:
            return [m for t, m in self.published if t == topic]

    # --- backend interface ---

    def new(self, type_name):
        return Bag()

    def subscribe(self, topic, type_name):
        self.subscribed.add(topic)

    def stream(self, topic, type_name, depth=100):
        st = self.streams.get(topic)
        if st is None:
            st = self.streams[topic] = FakeStream(topic, depth)
        return st

    def latest(self, topic):
        with self.lock:
            msg = self.messages.get(topic)
        return None if msg is None else (msg, time.monotonic())

    def publish(self, topic, type_name, msg):
        with self.lock:
            self.published.append((topic, msg))
            # Like motion control, ignore upper body commands without a current stamp.
            sec = getattr(msg.header.stamp, "sec", 0)
            fresh = isinstance(sec, int) and abs(sec - time.time()) < 5
            if topic == aimdk.UPPER_BODY_TOPIC and self.track and fresh:
                for n, p in zip(aimdk.GROUP_JOINTS["arm"], msg.arm_pos):
                    self.joints[n] = p
                if self.mode == aimdk.HEAD_MODE:
                    for n, p in zip(aimdk.GROUP_JOINTS["head"], msg.head_pos):
                        self.joints[n] = p
                if msg.hand_sub_mode == aimdk.HAND_CLAW:
                    self.claws = {"left": msg.hand_pos[0], "right": msg.hand_pos[1]}
                self._refresh()

    def graph(self):
        topics = {t: ["fake"] for t in sorted(set(self.messages) | self.subscribed)}
        return {"topics": topics, "services": {s: ["fake"] for s in self.services}, "nodes": ["/fake"]}

    def stamp(self, header):
        now = time.time()
        header.stamp = Bag(sec=int(now), nanosec=int((now % 1) * 1e9))

    def call(self, service, type_name, request, attempts, attempt_timeout):
        self.calls.append((service, request))
        handler = self.services.get(service)
        if handler is None:
            raise TimeoutError(f"service {service} is not available")
        return handler(request)
