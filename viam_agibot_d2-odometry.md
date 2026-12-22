# Model viam:agibot:d2-odometry

A Viam `movement_sensor` for the D2 Max's odometry (`/fk_odometry`), which the robot works out from its
leg joints: linear velocity, angular velocity and orientation. The robot publishes it in the frame
`odom`, with `base_link` as the child.

The linear velocity uses Viam's convention, as a base's `SetVelocity` does: +Y is forward and +X is to the
right, in m/s. What the base is told to do is what this sensor reads back, and a service that reads a
movement sensor beside a Viam base needs no setting for it.

The robot sends the velocity in `odom` (a `nav_msgs/Odometry` should give it in the child frame, and the
D2's does not), so this sensor first turns it by the same message's orientation: facing 80° left of
where `odom` began and driving forward at 0.72 m/s, a D2 Max sent (0.13, 0.72), which is reported as
(0, 0.73).

The orientation and the angular velocity are passed on as the robot sends them, in `base_link`'s axes,
where +X is forward. A Viam base has +Y forward, so
[`d2_fragment_example.json`](d2_fragment_example.json) turns this sensor's frame 90° under the base.

### nav-stack

Use the sensor as SLAM's movement sensor and keep nav-stack's default `velocity_convention` of `viam`:

```json
{
  "movement_sensor": "odometry"
}
```

## Configuration

```json
{}
```

No attributes.

## DoCommand

`{"command": "odometry"}` returns the latest raw message, with the pose in `odom`.
