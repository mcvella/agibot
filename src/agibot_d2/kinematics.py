"""Kinematics of the D2 Max's legs, so the frame system can place them.

Where the joints are is the robot's own odometry's: the leg dimensions it uses for the hardware
revision its software calls T3.2, which its motion controller is also set up for. The robot carries
two URDFs as well, for the revisions T1.1 and T2.2, and neither is this robot: T1.1's legs are 31 mm
longer and its wheels 104 mm further apart. The shapes are estimates, since the robot carries no
meshes: every link here is a box.

A leg's chain starts at ``base_link``, the middle of the body with +X forward, +Y left and +Z up.
"""

from typing import Dict, List, Tuple

from agibot_g2.kinematics import Chain

# Config name -> the prefix of the robot's joint names.
LEGS: Dict[str, str] = {"front_left": "fl", "front_right": "fr", "rear_left": "rl", "rear_right": "rr"}

# Nominal values: the robot's table differs from leg to leg by up to 0.2 mm.
HIP_X_M = 0.282  # hip axis, ahead of (or behind) the middle of the body
HIP_Y_M = 0.080  # and out to the side
THIGH_X_M = 0.0585  # thigh axis from the hip's, further from the middle
THIGH_Y_M = 0.042  # and further out
THIGH_M = 0.275  # thigh axis down to the knee's
KNEE_Y_M = 0.045  # the calf sits outside the thigh
CALF_M = 0.290  # knee axis down to the wheel's
WHEEL_Y_M = 0.0495  # the wheel sits outside the calf

# The motion controller's limits are 0.5236, 2.4435 and 2.7629 rad. A sitting robot reports its knees
# at 2.777 and its hips at 0.530, and the frame system refuses a joint outside its limits, so these
# are wider. Nothing here moves a leg, so they bound nothing else.
LIMITS_RAD: Dict[str, float] = {"hip": 0.79, "thigh": 2.62, "knee": 3.0}
PARTS: Tuple[str, ...] = ("hip", "thigh", "knee")

# The wheel's radius is the one the robot's odometry is configured with. It agrees with the leg
# dimensions: a sitting robot's axles are 0.018 below the middle of its body, and its odometry has
# the body 0.118 above the floor.
WHEEL_RADIUS_M = 0.100
# Estimated shapes, in meters.
WHEEL_WIDTH_M = 0.06
HIP_BOX_M = (0.12, 0.08, 0.12)
THIGH_BOX_M = (0.07, 0.05, THIGH_M)
CALF_BOX_M = (0.045, 0.04, CALF_M)


def _num(v: float) -> str:
    return f"{v:.6g}"


def _xyz(x: float, y: float, z: float) -> str:
    return f"{_num(x)} {_num(y)} {_num(z)}"


def _link(name: str, box: Tuple[float, float, float], at: Tuple[float, float, float]) -> List[str]:
    return [
        f'  <link name="{name}">',
        "    <collision>",
        f'      <origin xyz="{_xyz(*at)}" rpy="0 0 0" />',
        "      <geometry>",
        f'        <box size="{_xyz(*box)}" />',
        "      </geometry>",
        "    </collision>",
        "  </link>",
    ]


def _joint(name: str, parent: str, child: str, at: Tuple[float, float, float], axis: str = "", limit: float = 0.0) -> List[str]:
    out = [
        f'  <joint name="{name}" type="{"revolute" if axis else "fixed"}">',
        f'    <parent link="{parent}" />',
        f'    <child link="{child}" />',
        f'    <origin xyz="{_xyz(*at)}" rpy="0 0 0" />',
    ]
    if axis:
        out.append(f'    <axis xyz="{axis}" />')
        out.append(f'    <limit lower="{_num(-limit)}" upper="{_num(limit)}" effort="220" velocity="21.572" />')
    return out + ["  </joint>"]


def joint_names(leg: str) -> List[str]:
    """The leg's joints that the chain moves. Its wheel also turns, but a turning wheel looks the same."""
    return [f"{LEGS[leg]}_{part}_joint" for part in PARTS]


def wheel_joint(leg: str) -> str:
    return f"{LEGS[leg]}_foot_joint"


def leg_urdf(leg: str) -> bytes:
    if leg not in LEGS:
        raise ValueError(f"leg must be one of {sorted(LEGS)}, got {leg!r}")
    p = LEGS[leg]
    fore = 1.0 if p[0] == "f" else -1.0
    left = 1.0 if p[1] == "l" else -1.0
    lines = ['<?xml version="1.0"?>', f'<robot name="d2_{leg}_leg">', '  <link name="base_link" />']
    lines += _link(f"{p}_hip_link", HIP_BOX_M, (fore * THIGH_X_M, left * THIGH_Y_M / 2, 0.0))
    lines += _link(f"{p}_thigh_link", THIGH_BOX_M, (0.0, left * KNEE_Y_M / 2, -THIGH_M / 2))
    lines += _link(f"{p}_calf_link", CALF_BOX_M, (0.0, 0.0, -CALF_M / 2))
    lines += _link(f"{p}_foot", (2 * WHEEL_RADIUS_M, WHEEL_WIDTH_M, 2 * WHEEL_RADIUS_M), (0.0, 0.0, 0.0))
    lines += _joint(f"{p}_hip_joint", "base_link", f"{p}_hip_link", (fore * HIP_X_M, left * HIP_Y_M, 0.0), "1 0 0", LIMITS_RAD["hip"])
    lines += _joint(
        f"{p}_thigh_joint", f"{p}_hip_link", f"{p}_thigh_link", (fore * THIGH_X_M, left * THIGH_Y_M, 0.0), "0 1 0", LIMITS_RAD["thigh"]
    )
    lines += _joint(f"{p}_knee_joint", f"{p}_thigh_link", f"{p}_calf_link", (0.0, left * KNEE_Y_M, -THIGH_M), "0 1 0", LIMITS_RAD["knee"])
    lines += _joint(f"{p}_foot_joint", f"{p}_calf_link", f"{p}_foot", (0.0, left * WHEEL_Y_M, -CALF_M))
    lines.append("</robot>")
    return ("\n".join(lines) + "\n").encode()


def leg_chain(leg: str) -> Chain:
    return Chain(leg_urdf(leg))
