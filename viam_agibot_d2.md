# Model viam:agibot:d2

Generic component for the whole AgiBot D2 Max quadruped: status, mode switching, docking, lights and raw
joint states, through the AimDK's ROS 2 interfaces. It has no frame.

Nothing here has been run on a D2 yet. The interfaces come from AgiBot's AimDK for the D2 Max (v0.1.0)
and from topics and services seen on a D2 Max Standard (firmware `test-kt2601-soc0-v0.8-rc10`); the
tests run against a simulated robot.

## Configuration

```json
{}
```

No attributes. Commands carry the source name `sdk_viam`; set `AIMDK_INPUT_SOURCE` in the module's `env`
to change it.

## Motion modes

| Mode                  | What it is | What this module can command |
|-----------------------|------------|------------------------------|
| `zero_torque`         | Joints limp. A standing robot collapses. The robot starts in this mode. | nothing |
| `damping`             | Joints damped. Not an emergency stop. | nothing |
| `stand`               | Standing | nothing |
| `sit`                 | Sitting | nothing |
| `flat_locomotion`     | Walking on flat ground and slopes | `d2-base` |
| `crawl_locomotion`    | Walking in a low posture | `d2-base` |
| `stair_locomotion`    | Walking on solid stairs | `d2-base` |
| `charging_locomotion` | Small steps, for lining up with the charger | `d2-base` |

Which modes a robot has, and which switches it allows, depend on its firmware. Earlier firmware called
the gaits `locomotion`, `crouch` and `negotiation_locomotion`; `set_mode` takes those names too.

Switching modes moves the robot, so make sure it has room and someone is at the emergency stop. The
robot answering that a switch succeeded means it accepted the request, and the mode's status stays
`transition` until it has finished. A switch is sent once: if the robot does not answer in 20 seconds
the command fails and says the result is unknown, and the robot may be switching anyway.

AgiBot does not document which controller the D2 obeys when the remote and this module both send
commands. Until that is known, keep the remote in hand.

## DoCommand

| Command        | Arguments | Description |
|----------------|-----------|-------------|
| `status`       |           | Mode, emergency stop, control source, charger input, battery percent, docking progress, Wi-Fi, software version, the hottest joint, each sensor's frame rate, and whether this module is sending a velocity. From the robot's state snapshot, which it sends once a second. |
| `state`        |           | The whole state snapshot, without the Wi-Fi password, serial number and MAC addresses it carries. |
| `get_mode`     |           | The current motion mode and its status (`idle`, `running`, `transition`), from `GetMcAction`. |
| `set_mode`     | `mode`    | Switch motion mode (`SetMcAction`). Leaving a gait also stops this module's velocity stream. The robot refuses some switches, and the error carries its reason. |
| `dock`         |           | Start walking to the charger and docking (`DockingCommand`). Returns whether the robot accepted. Nothing cancels it; `status` shows its progress under `docking`. |
| `joint_states` |           | Position, velocity, effort, coil and motor temperature and motor voltage of each of the 16 leg joints (`fl`, `fr`, `rl`, `rr` × `hip`, `thigh`, `knee`, `foot`). |
| `get_lights`   |           | The four lights: `illumination_1`, `illumination_2` (white, with a brightness) and `rgb_1`, `rgb_2` (colored). |
| `set_light`    | `light`, and `brightness_percent` (0 to 100) for a white light or any of `red`, `green`, `blue` (0 to 255) for a colored one | Set a light. A brightness of 0 is off. Lights go back to off when the robot restarts. |
| `ros_graph`    | `prefix` (optional topic/service prefix) | The ROS topics, services and nodes the module can see, plus its ROS environment and whether `aimdk_msgs` imports. For finding what a robot's firmware offers. |
| `ros_stats`    | `seconds` (optional, at most 10) | What components have read of each subscribed topic and, with `seconds`, each topic's measured rate. |

```json
{"command": "set_mode", "mode": "flat_locomotion"}
```

The module never publishes to `/aima/hal/joint/d2/command` and never calls the robot's emergency stop,
limb power, motor, safe mode or firmware services.
