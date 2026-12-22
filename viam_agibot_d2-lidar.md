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

## Cropping a point cloud (`extra.crop`)

A caller that uses only part of the cloud can ask for just that part with `extra` on `GetPointCloud`, so
the rest never crosses gRPC. Without `crop`, the whole cloud comes back: 86,400 points and 1.4 MB, ten
times a second. Sending that many whole clouds keeps the module busy enough that its other components
answer late, so a mapper should crop.

```json
{"crop": {"z_min": 0.15, "z_max": 1.8, "min_range": 0.05, "max_range": 25.0,
          "footprint": {"length": 0.8, "width": 0.24},
          "mount": {"x": 0.3614, "y": 0.0056, "z": 0.0166, "roll": 1.555, "pitch": 0.261, "theta": 1.563}}}
```

The keys are the ones [`g2-lidar`](viam_agibot_g2-lidar.md#cropping-a-point-cloud-extracrop) takes:
a height band (`z_min`, `z_max`), a range (`min_range`, `max_range`), the robot's own outline to drop
(`footprint`), and where the caller has this lidar (`mount`), which is the frame the others are judged
in. The mount is only used to choose points: the ones kept come back unchanged, still in the lidar's
frame. A bad `crop` fails the call with a message saying which key is wrong.

## DoCommand

`{"command": "info"}` returns the cloud's frame, size and fields.
