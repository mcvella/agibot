# Model viam:agibot:x2-lio

A `movement_sensor` with lidar-inertial odometry from the X2's chest lidar and the IMU inside it.
Every lidar sweep is registered in 6 DoF against a local map of recent keyframes, with the IMU
(about 130 Hz) predicting the motion between sweeps and placing each point where the lidar was
when it measured it. It is a port of [DLIO](https://github.com/vectr-ucla/direct_lidar_inertial_odometry)
(Chen, Nemiroff and Lopez, ICRA 2023; MIT license, see `src/agibot_x2/lio/native/LICENSE-DLIO`) to
plain C++ and Eigen, compiled with the module.

It reads both ROS topics itself, every message, so it gets the IMU at its full rate, which a
consumer polling through Viam cannot.

## Configuration

```json
{}
```

| Name | Type | Inclusion | Description |
|------|------|-----------|-------------|
| `lidar_topic` | string | Optional | Default `/aima/hal/sensor/lidar_chest_front/lidar_pointcloud`. |
| `imu_topic` | string | Optional | Default `/aima/hal/sensor/lidar_chest_front/imu`. |
| `lidar_mount` | object | Optional | The lidar in `base_link` (+X forward, +Y left, +Z up, on the floor): `x`, `y`, `z` in meters and `theta`, `pitch`, `roll` in radians, rotation Rz(theta)·Ry(pitch)·Rx(roll), as nav-stack takes a lidar mount. Default: the X2 Ultra's, with the waist at rest. |
| `imu_mount` | object | Optional | The IMU's axes in `base_link`, the same way. Default: the X2 Ultra's lidar IMU. |
| `params` | object | Optional | Estimator parameters by name (see `struct Params` in `src/agibot_x2/lio/native/include/lio/lio.hpp`), over the X2 defaults `keyframe_by_view: 1`, `crop_size: 0.3`, `voxel_res: 0.25`. `max_keyframes` (default `500`, `0` for no limit) caps the keyframes kept: past it, the ones farthest from the robot are dropped, which bounds the memory and the time per sweep. A 46 m walk makes about 20. |
| `max_imu_age_s` | float | Optional | Readings fail when no IMU sample came for this long (default `0.5`). |
| `max_scan_age_s` | float | Optional | Readings fail when no sweep was registered for this long (default `2.0`). |

Start it with the robot standing still: it calibrates the IMU's biases and gravity over the first 3 s.

## Readings

- **Position**: `base_link` in the odometry frame, which is where the robot stood when it started
  (+X its forward, +Y left, +Z up, gravity-aligned). It is not on the globe: as nav-stack reads a
  non-georeferenced pose, `latitude` is y and `longitude` x, in meters; altitude is z.
- **Orientation**: the full orientation, roll and pitch included.
- **Linear velocity**: in the body's axes, +X forward (as `x2-leg-odometry`).
- **Angular velocity**: in the body's axes, degrees per second.

No compass and no linear acceleration. A reading fails rather than report a stale pose: while the
IMU is calibrating, and when the IMU or the registrations stop (`max_imu_age_s`, `max_scan_age_s`).

## DoCommand

| Command | Returns |
|---------|---------|
| `{"command": "status"}` | The estimator's counters (sweeps, registered, keyframes kept and dropped, last fit), messages taken, the age of the newest IMU sample and registration, the pose, the last error and the settings. |
| `{"command": "reset"}` | Starts the estimator again from here. |

## With nav-stack

Point the SLAM service's `movement_sensor` at this component with
`"movement_sensor_velocity_convention": "x_forward"`. Its own lidar odometry is then redundant:
`"plane_odometry": "off"`.

On a recorded X2 walk (141 s, 36 m out and back, ending where it started) it registered 1071 of
1125 sweeps and ended 0.18 m and 4° from its start, against 1.33 m for the leg odometry, with the
IMU at only 19 Hz in that recording.
