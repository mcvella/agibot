# Model viam:agibot:g2-lidar

A Viam `camera` that serves point clouds from one of the G2's lidars, through `agibot_gdk.Lidar`.
`get_point_cloud` returns a binary PCD with `x y z` in meters (and `intensity` when the lidar reports
it), in the lidar's own frame. Points with NaN coordinates are dropped.

On a real G2 the front and back lidars each return about 20,000 points per scan, with fields
`x y z reflectivity tag timestamp`; only `x y z` are kept in the PCD.

## Frames

Both lidars are Livox Mid-360s on top of the chassis. Their poses relative to `base_link` (the
`base` component's frame) are in `/data/parameters/sensor/extrinsic_base_T_chassis_{front,back}_lidar.json`
on the robot; `struct_...` holds the CAD values. Each is tilted 10° down toward its own front.
`g2_fragment_example.json` uses G2-Genie's calibration:

| Component | Parent | Translation (mm) | Orientation |
|-----------|--------|------------------|-------------|
| `lidar-front` | `base` | 167.2, 209.5, 328.6 (front left) | faces forward, pitched 10° down |
| `lidar-back` | `base` | -242.2, -201.4, 328.2 (back right) | faces backward (180° yaw), pitched 10° down |

## Configuration

```json
{
  "lidar": "front"
}
```

| Name         | Type   | Inclusion | Description |
|--------------|--------|-----------|-------------|
| `lidar`      | string | Optional  | `front` (default), `back` or `chest`. The GDK on our test G2 has no chest lidar (`kLidarChest` is missing), so only `front` and `back` work there. |
| `timeout_ms` | float  | Optional  | How long to wait for a scan (default `1000`). |
| `image_size_px` | int | Optional | Size of the top-down image in pixels (default `640`); the panorama is as wide and a quarter as tall. |
| `image_range_m` | float | Optional | Meters from the lidar to the edge of the top-down image (default `10`). |

## Cropping a point cloud (`extra.crop`)

A caller that uses only part of the cloud can ask for just that part with `extra` on `GetPointCloud`, so
the rest never crosses gRPC. Without `crop`, the whole cloud comes back. On G2-Genie a 2D mapper
keeps about a fifth of each scan: 13% is floor, over half is above 2 m (mostly ceiling), and a tenth
to a third is the robot itself.

```json
{"crop": {"z_min": 0.15, "z_max": 2.0, "min_range": 0.0, "max_range": 10.0,
          "footprint": {"length": 0.627, "width": 0.646},
          "mount": {"x": 0.1672, "y": 0.2095, "z": 0.3686, "roll": 0.0026, "pitch": 0.1738, "theta": 0}}}
```

| Key | Description |
|-----|-------------|
| `z_min`, `z_max` | Height band to keep (m), in the frame `mount` puts the points in. Either may be left out. |
| `min_range`, `max_range` | Horizontal distance (m) from that frame's origin to keep. Either may be left out. |
| `footprint` | The robot's own outline in that frame, to drop the points that hit the robot itself: `length` and `width` (m) of a rectangle centered on the origin, or a `radius`. On G2-Genie that was 10% of a scan at one spot and 30% at another. |
| `mount` | Where the caller has this lidar: `x`, `y`, `z` in meters, `roll`, `pitch`, `theta` in radians. A point moves into the caller's frame as `Rz(theta) @ Ry(pitch) @ Rx(roll) @ p + (x, y, z)`; positive pitch tilts the lidar's +x down. These are nav-stack's lidar `mount` keys. Left out, the crop is judged in the lidar's own frame. |

The mount is only used to choose points: the ones kept come back unchanged, still in the lidar's
frame. A bad `crop` fails the call with a message saying which key is wrong.

## DoCommand

| Command | Description |
|---------|-------------|
| `info`  | Size, point step, field names and timestamp of the latest scan. When the scan has them, also `point_time_span` (the last point's `timestamp` minus the first's, in the field's units: how long the lidar took to sweep this scan) and `tag_counts` (points per Livox `tag` value; the bits mark points the lidar judges to be noise, and which return each point is; see Livox's protocol docs). |

## Images

`GetImages` returns two JPEG projections of the latest scan, so the lidar shows in the Viam app's camera card:

| Source name | What it shows |
|-------------|---------------|
| `<lidar>-top` (e.g. `front-top`) | Bird's-eye view centered on the lidar (white cross). Forward is up, left is left, color is height (blue low, red high). Covers `image_range_m` in every direction. |
| `<lidar>-panorama` (e.g. `front-panorama`) | Spherical range image: azimuth across (forward in the middle, behind at both edges), elevation up, color is distance (red near, blue far). |

Pass `filter_source_names` to get just one.

