# Model viam:agibot:d2-movementsensor

A Viam `movement_sensor` for the D2 Max's torso IMU (`/aima/hal/imu/torso/state`, 500 Hz): orientation,
angular velocity and linear acceleration. For linear velocity use
[`d2-odometry`](viam_agibot_d2-odometry.md).

The IMU reports in the robot's own axes, where +X is forward. A Viam base has +Y forward, so
[`d2_fragment_example.json`](d2_fragment_example.json) turns this sensor's frame 90° under the base.

## Configuration

```json
{}
```

No attributes.

## DoCommand

`{"command": "imu"}` returns the latest raw message.
