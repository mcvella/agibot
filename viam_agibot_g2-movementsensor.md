# Model viam:agibot:g2-movementsensor

Viam `movement_sensor` from a G2 IMU (`Imu.get_latest_imu`), plus a linear velocity. SLAM (such as nav-stack) needs
the linear velocity to see the robot move forward: the IMU alone only gives turns. `linear_velocity` picks it:

- `tf` (the default): AgiBot's chassis odometry, the `odom` frame in the GDK's TF tree (`TF.lookup_transform`).
  It is published even when AgiBot's SLAM is off. The velocity is the change in the robot's pose over the last
  0.2 s. When the frame is missing, more than 1 s old or jumps (it resets now and then), the sensor uses the
  commanded velocity instead and logs a warning; `get_readings` says which in `linear_velocity_source`.
- `commanded`: the velocity this module's `g2-base` last sent to the chassis (`Pnc.move_chassis`). It is what was
  asked for, not a measurement: it leads the chassis while it speeds up or slows down, and it is zero during
  `move_straight`, `spin` and other moves that AgiBot's navigation (`Pnc` tasks) runs. A velocity the base hasn't
  re-sent for 1 s reads as zero. It only knows about the base in the same module, so configure a
  `viam:agibot:g2-base` too.
- `none`: no linear velocity.

`odometry: true` takes pose and velocity from AgiBot's SLAM (`Slam.get_odom_info`) instead. It needs AgiBot's SLAM
running: otherwise every call logs `Slam odom is null` and returns nothing.

| Method                    | Source |
|---------------------------|--------|
| `get_linear_velocity`     | `linear_velocity`, or AgiBot's SLAM with `odometry` (m/s) |
| `get_angular_velocity`    | IMU (deg/s) |
| `get_linear_acceleration` | IMU (m/s², with gravity) |
| `get_orientation`         | AgiBot's SLAM pose (only with `odometry`) |
| `get_position`            | Not supported: odometry is local, not GPS. With `odometry`, `get_readings` has `position_meters`. |

Linear velocity follows Viam's convention, the same as `Base.set_velocity`: y forward, x right. With nav-stack,
keep its default `velocity_convention` of `viam`.

The IMUs report acceleration in g, although the GDK documents m/s²; the sensor gives m/s². The chassis IMU is
mounted upside down (z down), so for `imu: chassis` the sensor also turns its readings into the base's axes
(x right, y forward, z up, so a counterclockwise turn is positive). Only its z axis was checked on a robot; x and
y are taken as front-right-down. The `front` and `back` IMUs are z up and tilted about 10°, like the lidars, and
keep their own axes.

With `odometry`, `get_readings` also reports the odometry's stationary and slipping flags and localization confidence
and state when the GDK provides them.

## Configuration

```json
{
  "imu": "chassis"
}
```

| Name              | Type   | Inclusion | Description |
|-------------------|--------|-----------|-------------|
| `imu`             | string | Optional  | `chassis` (default), `front` or `back`. Older GDKs also have `chest`. |
| `timeout_ms`      | float  | Optional  | How long to wait for IMU data (default `1000`). |
| `linear_velocity` | string | Optional  | `tf` (default), `commanded` or `none`; see above. Leave out with `odometry`. |
| `odometry`        | bool   | Optional  | Use AgiBot's SLAM for pose and velocity (default `false`). Needs the robot's SLAM running. |

## DoCommand

| Command   | Description |
|-----------|-------------|
| `tf_odom` | AgiBot's chassis odometry from the TF tree: pose (`x_m`, `y_m`, `yaw_deg`), velocity in the robot's frame (`forward_mps`, `left_mps`, `yaw_rate_deg_per_sec`) and `age_s`. |
| `odom`    | The raw message from AgiBot's SLAM (only with `odometry`). |
| `imu`     | The raw IMU message, in the IMU's own axes and units. `"imu": "front"` (or `back`, `chassis`) reads another IMU. |
