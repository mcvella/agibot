# Model viam:agibot:d2-movementsensor

A Viam `movement_sensor` for the D2 Max's torso IMU (`/aima/hal/imu/torso/state`, 500 Hz): orientation,
angular velocity and linear acceleration. For linear velocity use
[`d2-odometry`](viam_agibot_d2-odometry.md).

## Configuration

```json
{}
```

No attributes.

## DoCommand

`{"command": "imu"}` returns the latest raw message.
