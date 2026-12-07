# Model viam:agibot:g2-movementsensor

Viam `movement_sensor` from a G2 IMU (`Imu.get_latest_imu`), plus a linear velocity from one of:

- `commanded_velocity` (the default): the velocity this module's `g2-base` last sent to the chassis
  (`Pnc.move_chassis`). The GDK reports no wheel speeds, so this is the only forward speed available without
  AgiBot's SLAM. SLAM (such as nav-stack) needs it to see the robot move forward: the IMU alone only gives turns.
- `odometry`: the chassis odometry from AgiBot's SLAM (`Slam.get_odom_info`), which also gives pose. Needs
  AgiBot's SLAM running: otherwise every call logs `Slam odom is null` and returns nothing. Turning it on turns
  `commanded_velocity` off.

| Method                    | Source |
|---------------------------|--------|
| `get_linear_velocity`     | Commanded velocity, or odometry with `odometry` (m/s) |
| `get_angular_velocity`    | IMU (deg/s) |
| `get_linear_acceleration` | IMU (m/s², with gravity) |
| `get_orientation`         | Odometry pose (only with `odometry`) |
| `get_position`            | Not supported: odometry is local, not GPS. `get_readings` has `position_meters`. |

Linear velocity follows Viam's convention, the same as `Base.set_velocity`: y forward, x right. With nav-stack,
keep its default `velocity_convention` of `viam`.

The IMUs report acceleration in g, although the GDK documents m/s²; the sensor gives m/s². The chassis IMU is
mounted upside down (z down), so for `imu: chassis` the sensor also turns its readings into the base's axes
(x right, y forward, z up, so a counterclockwise turn is positive). Only its z axis was checked on a robot; x and
y are taken as front-right-down. The `front` and `back` IMUs are z up and tilted about 10°, like the lidars, and
keep their own axes.

The commanded velocity is what was asked for, not a measurement: it leads the chassis while it speeds up or slows
down, and it is zero during `move_straight`, `spin` and other moves that AgiBot's navigation (`Pnc` tasks) runs.
A velocity the base hasn't re-sent for 1 s reads as zero. It only knows about the base in the same module, so
configure a `viam:agibot:g2-base` too.

With `odometry`, `get_readings` also reports the odometry's stationary and slipping flags and localization confidence
and state when the GDK provides them.

## Configuration

```json
{
  "imu": "chassis"
}
```

| Name                 | Type   | Inclusion | Description |
|----------------------|--------|-----------|-------------|
| `imu`                | string | Optional  | `chassis` (default), `front` or `back`. Older GDKs also have `chest`. |
| `timeout_ms`         | float  | Optional  | How long to wait for IMU data (default `1000`). |
| `commanded_velocity` | bool   | Optional  | Report the velocity the `g2-base` sends the chassis as linear velocity (default `true`, `false` with `odometry`). `false` leaves only the IMU. |
| `odometry`           | bool   | Optional  | Use AgiBot's SLAM for pose and velocity (default `false`). Needs the robot's SLAM running. |

## DoCommand

| Command | Description |
|---------|-------------|
| `odom`  | The raw odometry message (only with `odometry`). |
| `imu`   | The raw IMU message, in the IMU's own axes and units. `"imu": "front"` (or `back`, `chassis`) reads another IMU. |
