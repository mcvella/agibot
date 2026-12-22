# Model viam:agibot:d2-odometry

A Viam `movement_sensor` for the D2 Max's odometry (`/fk_odometry`), which the robot works out from its
leg joints: linear velocity, angular velocity and orientation. AgiBot's developer kit does not document
the topic; a D2 Max Standard publishes it in the frame `odom`, with `base_link` as the child.

The velocities are passed on as the robot sends them. A `nav_msgs/Odometry` gives them in the child
frame, the robot's body. Whether the D2 does has not been checked, so walk it forward after a turn and
confirm `linear_velocity.x` stays positive before relying on it.

## Configuration

```json
{}
```

No attributes.

## DoCommand

`{"command": "odometry"}` returns the latest raw message, with the pose in `odom`.
