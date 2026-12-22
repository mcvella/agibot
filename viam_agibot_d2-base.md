# Model viam:agibot:d2-base

A Viam `base` that walks the D2 Max by streaming `/aima/mc/locomotion/velocity` at 50 Hz. The robot has to
be in a gait such as `flat_locomotion` (or set `auto_mode`).

Walking has not been tried on a D2 yet: check each direction at low speed, with room around the robot
and someone at the emergency stop.

- `set_velocity` and `set_power` walk until `stop` (or a new command). `linear.y` is forward,
  `linear.x` is to the right, `angular.z` is counterclockwise.
- `move_straight` and `spin` walk at the given speed for distance / speed seconds, then stop. Walking
  is open-loop, so the robot covers roughly, not exactly, the distance or angle asked for.
- AgiBot's example program only sends 0.2 to 1.0 m/s forward or sideways and 0.1 to 1.0 rad/s turning,
  so the robot may not start moving for a slower command. This model sends what it is asked for, up to
  its caps.
- It refuses to start walking while the robot reports an emergency stop.
- **Stopping.** AgiBot does not promise that the D2 stops when velocity commands stop arriving. `stop`
  sends zero velocities, and so does removing the component or shutting the module down. A module that
  is killed, or a robot computer that hangs, sends none. Do not treat a lost connection as a stop.

## Configuration

```json
{}
```

| Name                       | Type  | Inclusion | Description |
|----------------------------|-------|-----------|-------------|
| `max_forward_m_per_sec`    | float | Optional  | Forward speed cap, and full power for `set_power` (default `0.5`). |
| `max_lateral_m_per_sec`    | float | Optional  | Sideways speed cap (default `0.4`). |
| `max_angular_degs_per_sec` | float | Optional  | Turning speed cap (default `57.3`, 1 rad/s). |
| `auto_mode`                | bool  | Optional  | Switch to `flat_locomotion` instead of failing, and wait for the switch to finish (default `false`). The robot may refuse the switch from some modes. |
| `width_m`                  | float | Optional  | The robot's width, which `get_properties` reports (default `0`, unknown: AgiBot's developer kit gives no dimensions). |

Mode switching and status are on the [`d2`](viam_agibot_d2.md) component.
