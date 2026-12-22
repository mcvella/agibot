import asyncio
import os
import sys

import pytest

os.environ["AGIBOT_GDK_INIT_WAIT"] = "0"
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
sys.path.insert(0, os.path.dirname(__file__))

import fake_gdk  # noqa: E402

from agibot_g2 import gdk  # noqa: E402


@pytest.fixture(autouse=True)
def fake():
    fake_gdk.WORLD.reset()
    gdk.reset_for_tests(fake_gdk)
    from agibot_g2 import arm, base, gripper

    gripper._last_command.clear()
    gripper._motion_lock = asyncio.Lock()  # bound to each test's event loop
    base.reset_for_tests()
    arm.reset_for_tests()
    yield fake_gdk.WORLD


@pytest.fixture(autouse=True)
def x2ros():
    import fake_ros

    from agibot_x2 import aimdk, base, ros

    world = fake_ros.FakeRos()
    ros.reset_for_tests(world)
    aimdk.reset_for_tests()
    yield world
    aimdk.reset_for_tests()
    base.velocity_stream().set(0.0, 0.0, 0.0)
    base.velocity_stream().streamer.stop()
    ros.reset_for_tests(None)


@pytest.fixture
def d2ros(x2ros):
    """A simulated D2 Max in place of the simulated X2. The X2 fixture still cleans up the shared ROS state."""
    import fake_d2

    from agibot_x2 import ros

    world = fake_d2.FakeD2()
    ros.reset_for_tests(world)
    return world
