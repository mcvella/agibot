# Model viam:agibot:d2-camera

A Viam `camera` for one of the D2 Max's cameras.

| `camera`    | What it is | Images | Point cloud |
|-------------|------------|--------|-------------|
| `front`     | Front color camera, `/aima/hal/camera/front/image_raw` (1920x1080) | JPEG | no |
| `tof_left`  | Left time-of-flight camera, `/aima/hal/tof/left/depth_image` (240x156) | depth map | yes |
| `tof_right` | Right time-of-flight camera | depth map | yes |
| `tof_back`  | Rear time-of-flight camera | depth map | yes |

## Configuration

```json
{
  "camera": "front"
}
```

| Name           | Type   | Inclusion | Description |
|----------------|--------|-----------|-------------|
| `camera`       | string | Optional  | Which camera (default `front`). |
| `downscale`    | int    | Optional  | Serve the front camera's image `1`, `2` or `4` times smaller each way (default `2`, 960x540). On the Standard the module runs on the computer that balances the robot, and full-size frames cost it the most. |
| `jpeg_quality` | int    | Optional  | JPEG quality for the front camera (default `85`). |
| `timeout_ms`   | float  | Optional  | How long to wait for an image (default `2000`). |

## Properties

`get_properties` gives each camera's intrinsics, scaled to the image it serves. The front camera's
info describes a 2560x1440 image while its images are 1920x1080: the same view made smaller, so the
intrinsics are scaled by 0.75 and then by `downscale`. Depth images are served at their full 240x156,
whatever `downscale` is.

The time-of-flight cameras' distortion is given as Viam's `brown_conrady`. The front camera's is
OpenCV's rational model, which Viam has no name for, so its properties carry no distortion: read the
eight coefficients from the `info` command.

## Frame

Images and points are in each camera's own frame: +Z into the scene, +X to the right of the image.
[`d2_fragment_example.json`](d2_fragment_example.json) has each camera's frame under a Viam base.

## DoCommand

`{"command": "info"}` returns the camera's topics and its raw camera info.
