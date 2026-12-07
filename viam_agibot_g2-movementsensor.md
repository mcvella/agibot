# Model viam:agibot:g2-movementsensor

Viam `movement_sensor` from AgiBot's chassis odometry and a G2 IMU. The chassis odometry is the `odom` frame in
the GDK's TF tree (`TF.lookup_transform`), published even when AgiBot's SLAM is off. It gives the heading and, by
default, both velocities: SLAM (such as nav-stack) needs a linear velocity to see the robot move forward, and the
odometry's heading doesn't drift while parked, where the gyro's wanders by a few hundredths of a degree a second.

The velocities are the change in the robot's pose over the last 0.2 s, so they lag a turn by about 0.1 s (3.5° at
35°/s). The heading doesn't lag: for SLAM, take the heading from `get_orientation` (see [nav-stack](#nav-stack)).

`linear_velocity` picks the linear velocity:

- `tf` (the default): the odometry. When the `odom` frame is missing, more than 1 s old or jumps (a reset), the
  sensor uses the commanded velocity instead and logs a warning; `get_readings` says which in
  `linear_velocity_source`.
- `commanded`: the velocity this module's `g2-base` last sent to the chassis (`Pnc.move_chassis`). It is what was
  asked for, not a measurement: it leads the chassis while it speeds up or slows down, and it is zero during
  `move_straight`, `spin` and other moves that AgiBot's navigation (`Pnc` tasks) runs. A velocity the base hasn't
  re-sent for 1 s reads as zero. It only knows about the base in the same module, so configure a
  `viam:agibot:g2-base` too.
- `none`: no linear velocity.

`angular_velocity` picks the turn rate:

- `tf` (the default): the odometry's yaw rate, about z only. When the `odom` frame is missing, stale or jumps, the
  sensor uses the IMU's gyro instead; `get_readings` says which in `angular_velocity_source`.
- `imu`: the IMU's gyro, all three axes.

`odometry: true` takes the heading and linear velocity from AgiBot's SLAM (`Slam.get_odom_info`) instead. It needs
AgiBot's SLAM running: otherwise every call logs `Slam odom is null` and returns nothing.

| Method                    | Source |
|---------------------------|--------|
| `get_linear_velocity`     | `linear_velocity`, or AgiBot's SLAM with `odometry` (m/s) |
| `get_angular_velocity`    | `angular_velocity` (deg/s) |
| `get_orientation`         | The odometry's heading, a rotation about z (counterclockwise positive); AgiBot's SLAM pose with `odometry`. Fails, rather than falling back, when the `odom` frame is missing, stale or jumps. |
| `get_linear_acceleration` | IMU (m/s², with gravity) |
| `get_position`            | Not supported: odometry is local, not GPS. With `odometry`, `get_readings` has `position_meters`. |

The heading is relative to where the odometry started, not to north or to a map. Without `odometry` it is left out
of `get_readings`: nav-stack reads an orientation there before `get_orientation`, and takes a theta under 2π as
radians, though Viam's is in degrees.

Velocities follow Viam's convention, the same as `Base.set_velocity`: y forward, x right, and z up, so a
counterclockwise turn is positive.

The IMUs report acceleration in g, although the GDK documents m/s²; the sensor gives m/s². The chassis IMU is
mounted upside down (z down), so for `imu: chassis` the sensor also turns its readings into the base's axes
(x right, y forward, z up). Only its z axis was checked on a robot; x and y are taken as front-right-down. The
`front` and `back` IMUs are z up and tilted about 10°, like the lidars, and keep their own axes.

With `odometry`, `get_readings` also reports the odometry's stationary and slipping flags and localization confidence
and state when the GDK provides them.

### nav-stack

Use the sensor as both the movement sensor and the heading sensor, and keep nav-stack's default
`velocity_convention` of `viam`:

```json
{
  "movement_sensor": "imu",
  "heading_sensor": "imu"
}
```

With `heading_sensor`, nav-stack takes the turn between readings from changes in `get_orientation`, so it has no
lag and no drift, and it still refuses a heading that jumps faster than the robot can turn. Without it, nav-stack
integrates `get_angular_velocity`.

## Configuration

```json
{
  "imu": "chassis"
}
```

| Name               | Type   | Inclusion | Description |
|--------------------|--------|-----------|-------------|
| `imu`              | string | Optional  | `chassis` (default), `front` or `back`. Older GDKs also have `chest`. |
| `timeout_ms`       | float  | Optional  | How long to wait for IMU data (default `1000`). |
| `linear_velocity`  | string | Optional  | `tf` (default), `commanded` or `none`; see above. Leave out with `odometry`. |
| `angular_velocity` | string | Optional  | `tf` (default) or `imu`; see above. |
| `odometry`         | bool   | Optional  | Use AgiBot's SLAM for heading and linear velocity (default `false`). Needs the robot's SLAM running. |

## DoCommand

| Command   | Description |
|-----------|-------------|
| `tf_odom` | AgiBot's chassis odometry from the TF tree: pose (`x_m`, `y_m`, `yaw_deg`), velocity in the robot's frame (`forward_mps`, `left_mps`, `yaw_rate_deg_per_sec`) and `age_s`. |
| `odom`    | The raw message from AgiBot's SLAM (only with `odometry`). |
| `imu`     | The raw IMU message, in the IMU's own axes and units. `"imu": "front"` (or `back`, `chassis`) reads another IMU. |
