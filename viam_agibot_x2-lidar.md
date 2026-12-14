# Model viam:agibot:x2-lidar

A Viam `camera` that serves the X2 Ultra's chest lidar (`/aima/hal/sensor/lidar_chest_front/lidar_pointcloud`,
10 Hz, frame `lidar_chest_front`) as PCD point clouds with x, y, z and intensity in meters.

## Configuration

```json
{}
```

| Name         | Type  | Inclusion | Description |
|--------------|-------|-----------|-------------|
| `timeout_ms` | float | Optional  | How long to wait for a point cloud (default `2000`). |
| `image_size_px` | int | Optional | Size of the top-down image in pixels (default `640`); the panorama is as wide and a quarter as tall. |
| `image_range_m` | float | Optional | Meters from the lidar to the edge of the top-down image (default `10`). |
| `point_times` | bool | Optional | Add a `time` field to the PCD: the seconds from the scan's first point to each point, with the points sorted by it (default `false`). A scan takes about 95 ms to sweep, so a consumer that corrects for the lidar's own motion needs this. |

## Frame

Points are in the lidar's own frame. To place them on the robot, give the component AgiBot's mount
from its description: parent `waist` (whose chain ends at `torso_link`), translation
`{"x": 102.63, "y": 0, "z": 181.58}` mm, orientation `ov_degrees` `{"x": 0, "y": 1, "z": 0, "th": -90}`
(-90° about the forward axis: the lidar is mounted on its side). The
[example fragment](x2_fragment_example.json) has it. The lidar then moves with the waist.

## Asking for the times of one cloud

A caller can pass these in the `extra` of `GetPointCloud`, so that one reader gets them and every
other reader of the lidar gets the plain cloud:

| `extra` key | Type | What it does |
|-------------|------|--------------|
| `point_times` | bool | Add the `time` field for this cloud, or leave it out, whatever the attribute says. |
| `stamp` | bool | Begin the PCD's header with a comment, `# stamp_ns <n>`: when the first point of the cloud was measured, in nanoseconds on the robot's clock. |

`GetPointCloud` returns the newest scan, which a caller that polls gets up to a scan period after it
was taken, and the reply has no place for a time. The comment is how the caller can tell when the
scan was taken, and with `time` when each point was. PCD readers skip a comment line, so a reader
that does not know it is not affected.

## DoCommand

`{"command": "info"}` returns the cloud's frame, size and fields.

## Images

`GetImages` returns two JPEG projections of the latest scan, so the lidar shows in the Viam app's camera card.
The lidar is mounted on its side, so the images first turn its points into the torso's axes (AgiBot's
mount: forward stays forward, the lidar's +Z is left and its +Y is down):

| Source name | What it shows |
|-------------|---------------|
| `<lidar>-top` (e.g. `chest-top`) | Bird's-eye view centered on the lidar (white cross). Forward is up, left is left, color is height (blue low, red high). Covers `image_range_m` in every direction. |
| `<lidar>-panorama` (e.g. `chest-panorama`) | Spherical range image: azimuth across (forward in the middle, behind at both edges), elevation up, color is distance (red near, blue far). |

Pass `filter_source_names` to get just one.

