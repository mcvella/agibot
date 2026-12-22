# Model viam:agibot:d2-odometry

A Viam `movement_sensor` for the D2 Max's odometry (`/fk_odometry`), which the robot works out from its
leg joints: linear velocity, angular velocity and orientation. The robot publishes it in the frame
`odom`, with `base_link` as the child.

The velocities are passed on as the robot sends them. A `nav_msgs/Odometry` gives them in the child
frame, the robot's body, where +X is forward. A Viam base has +Y forward, so
[`d2_fragment_example.json`](d2_fragment_example.json) turns this sensor's frame 90° under the base.

## Configuration

```json
{}
```

No attributes.

## DoCommand

`{"command": "odometry"}` returns the latest raw message, with the pose in `odom`.
