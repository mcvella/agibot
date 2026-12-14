# Model viam:agibot:x2-movementsensor

A Viam `movement_sensor` for one of the X2's IMUs (orientation, angular velocity, linear acceleration),
plus position from the X2 Ultra's GNSS module when `gnss` is on. The X2 reports no linear velocity.

| `imu`    | Topic |
|----------|-------|
| `torso`  | `/aima/hal/imu/torso/state` (default, 500 Hz) |
| `chest`  | `/aima/hal/imu/chest/state` (500 Hz) |
| `lidar`  | `/aima/hal/sensor/lidar_chest_front/imu` (200 Hz, inside the lidar and so fixed to it; rates and acceleration only, GetOrientation is not supported) |
| `rgbd`   | `/aima/hal/sensor/rgbd_head_front/imu` |
| `stereo` | `/aima/hal/sensor/stereo_head_front/imu` |

## Configuration

```json
{
  "imu": "torso",
  "gnss": false
}
```

| Name   | Type   | Inclusion | Description |
|--------|--------|-----------|-------------|
| `imu`  | string | Optional  | Which IMU (default `torso`). |
| `gnss` | bool   | Optional  | Report position from `/aima/hal/sensor/gnss` (default `false`). |

## DoCommand

`{"command": "imu"}` and `{"command": "gnss"}` return the latest raw messages.
