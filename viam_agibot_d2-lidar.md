# Model viam:agibot:d2-lidar

A Viam `camera` that serves one of the D2 Max's RoboSense Airy lidars (`/aima/hal/lidar/front/point_cloud`,
10 Hz, frame `rslidar_front`) as PCD point clouds with x, y, z and intensity in meters.

## Configuration

```json
{}
```

| Name            | Type   | Inclusion | Description |
|-----------------|--------|-----------|-------------|
| `lidar`         | string | Optional  | `front` (default), or `rear` for the flagship's second lidar. |
| `timeout_ms`    | float  | Optional  | How long to wait for a point cloud (default `2000`). |
| `image_size_px` | int    | Optional  | Size of the top-down image in pixels (default `640`); the panorama is as wide and a quarter as tall. |
| `image_range_m` | float  | Optional  | Meters from the lidar to the edge of the top-down image (default `10`). |

## Frame

Points are in the lidar's own frame: the front lidar looks forward along its +Z and is rolled 15° about
it. [`d2_fragment_example.json`](d2_fragment_example.json) has its frame under a Viam base.

## Images

`GetImages` returns two JPEG projections of the latest scan, so the lidar shows in the Viam app's camera
card: `<lidar>-top` (bird's-eye view, color is height) and `<lidar>-panorama` (range image, color is
distance). The front lidar's are turned to the robot's axes, so the top view has forward at the top;
the rear lidar's are drawn in its own axes. Pass `filter_source_names` to get just one.

## DoCommand

`{"command": "info"}` returns the cloud's frame, size and fields.
