import asyncio

from viam.module.module import Module

# Importing the models registers them.
from agibot_d2.base import D2Base  # noqa: F401
from agibot_d2.camera import D2Camera  # noqa: F401
from agibot_d2.d2 import D2  # noqa: F401
from agibot_d2.leg import D2Leg  # noqa: F401
from agibot_d2.lidar import D2Lidar  # noqa: F401
from agibot_d2.movement_sensor import D2MovementSensor  # noqa: F401
from agibot_d2.odometry import D2Odometry  # noqa: F401
from agibot_d2.power_sensor import D2PowerSensor  # noqa: F401
from agibot_g2.arm import G2Body, G2Head, G2LeftArm, G2RightArm  # noqa: F401
from agibot_g2.base import G2Base  # noqa: F401
from agibot_g2.camera import G2Camera  # noqa: F401
from agibot_g2.face import G2Face  # noqa: F401
from agibot_g2.g2 import G2  # noqa: F401
from agibot_g2.gripper import G2LeftGripper, G2RightGripper  # noqa: F401
from agibot_g2.lidar import G2Lidar  # noqa: F401
from agibot_g2.movement_sensor import G2MovementSensor  # noqa: F401
from agibot_g2.power_sensor import G2PowerSensor  # noqa: F401
from agibot_g2.ultrasonic import G2Ultrasonic, G2UltrasonicCamera  # noqa: F401
from agibot_x2.arm import X2Head, X2LeftArm, X2LeftLeg, X2RightArm, X2RightLeg, X2Waist  # noqa: F401
from agibot_x2.base import X2Base  # noqa: F401
from agibot_x2.camera import X2Camera  # noqa: F401
from agibot_x2.gripper import X2LeftGripper, X2RightGripper  # noqa: F401
from agibot_x2.lidar import X2Lidar  # noqa: F401
from agibot_x2.movement_sensor import X2MovementSensor  # noqa: F401
from agibot_x2.odometry import X2LegOdometry  # noqa: F401
from agibot_x2.power_sensor import X2PowerSensor  # noqa: F401
from agibot_x2.voice import X2VoiceAssistant  # noqa: F401
from agibot_x2.x2 import X2  # noqa: F401

if __name__ == "__main__":
    asyncio.run(Module.run_from_registry())
