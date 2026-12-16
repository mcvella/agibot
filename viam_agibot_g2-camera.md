# Model viam:agibot:g2-camera

Viam `camera` for one of the G2's physical cameras, through `agibot_gdk.Camera`. Configure one
component per camera.

On the G2 we tested (GDK on G2-Genie, omnipicker grippers), these GDK streams deliver frames:

| Physical camera | `camera` | Streams | Size |
|-----------------|----------|---------|------|
| Head RGB-D (RealSense) | `head` | `head_color` (JPEG), `head_depth` (16-bit mm, `RS2_FORMAT_Z16`) | 640×400 each |
| Head stereo pair | `head_stereo` | `head_stereo_left`, `head_stereo_right` (JPEG, color only) | 1920×1536 each |
| Left cheek fisheye | `head_left_fisheye` | color (JPEG) | 1920×1536 |
| Right cheek fisheye | `head_right_fisheye` | color (JPEG) | 1920×1536 |
| Back of head fisheye | `head_back_fisheye` | color (JPEG) | 1920×1536 |
| Left gripper | `hand_left` | color | 1280×1056 |
| Right gripper | `hand_right` | color | 1280×1056 |

The hand depth and upper/lower hand streams return no frames there. The `probe` command lists what
your robot delivers.

The three head fisheyes deliver frames only when the robot publishes them. AgiBot's
`camera_copilot` app publishes the cameras listed in
`/home/agi/app/conf/deploy/camera_copilot/thor_camera_conf.json`, and its stock file lists only the
stereo pair, the RealSense and the gripper cameras. To publish the fisheyes, copy the `cam32`,
`cam34` and `cam36` entries (which AgiBot's `camera_box` profile has) into that file with
`"publish": true`, then restart AgiBot's `camera_service` and then `camera_copilot`, in that order.
Restarting `camera_copilot` alone can leave it receiving no frames, so every camera, not just the
fisheyes, returns "Failed to get latest image". Stop `camera_service` with SIGTERM, wait for the
launcher to start it again, then stop `camera_copilot` with SIGKILL (it ignores SIGTERM); the
launcher restarts it too. Stop only those two processes, by PID, and never run a second
`launcher`. Check `/home/agi/app/logs/cosine_runner.log.INFO.*`: each camera's "Frames processed"
should climb at about 30 fps. An AgiBot software update may replace the file.

`get_images` returns every stream of the camera (filter with `filter_source_names`): JPEG for color
(JPEG and PNG from the robot pass through unchanged) and Viam raw depth (`image/vnd.viam.dep`,
millimeters) for depth. The GDK stamps frames with a monotonic clock, so images carry no capture time.

`get_point_cloud` works for cameras with depth (`head`, or any single `*_depth` stream): a binary PCD in
meters in the depth camera's optical frame (x right, y down, z forward), built from the depth image
and the GDK's intrinsics. For `head`, each point takes the color of the pixel it projects to in
`head_color`, treating the RealSense's color and depth sensors as co-located (they are about 15 mm
apart, so colors can be slightly off at object edges).

## Frames

The URDF has no camera links. The G2 keeps each camera's pose in its own calibration files, in
`/data/parameters/sensor/` on the robot: `extrinsic_end_T_<camera>.json` holds the per-robot
calibration and `struct_end_T_<camera>.json` holds the CAD values. Rotations are quaternions
(w, x, y, z) for optical frames: z out of the lens, x to the image's right, y down. For the head
cameras, "end" is `head_link3`, which is the `head` arm's end frame. For the gripper cameras it is
`gripper_{l,r}_camera_link`, which is the arm's end frame turned +90° (left) or -90° (right) about z.

The frames in `g2_fragment_example.json` come from G2-Genie's calibration (the `_mani` files for the
head). Each translation is the camera's optical center, in millimeters in the parent frame. The
CAD values differ by less than a centimeter. `camera-forehead` uses the depth sensor's pose, because
point clouds are in that frame; the color sensor is 23.6 mm to its right. `camera-mouth` uses the
left stereo camera; the right one is 60.2 mm to its right.

| Component | Parent | Translation (mm) | Points |
|-----------|--------|------------------|--------|
| `camera-forehead` (`head`) | `head` | 95, 40.7, 99.7 | forward, 25° down from the head's x axis |
| `camera-mouth` (`head_stereo`) | `head` | 82.8, 33.5, -46.7 | forward, 15° down |
| `camera-left-cheek` (`head_left_fisheye`) | `head` | 54, 79.7, -13.7 | to the robot's left, 9° down |
| `camera-right-cheek` (`head_right_fisheye`) | `head` | 44.8, -80.6, -11.2 | to the robot's right, 9° down |
| `camera-head-back` (`head_back_fisheye`) | `head` | -87.3, 4.8, 63.9 | backward, 9° down |
| `camera-left-hand` | `arm-left` | 95.7, -3.1, 64 | along the gripper, 43° toward the arm's -x |
| `camera-right-hand` | `arm-right` | 97.2, 0.2, 68 | along the gripper, 44° toward the arm's -x |

## Configuration

```json
{
  "camera": "head"
}
```

| Name           | Type   | Inclusion | Description |
|----------------|--------|-----------|-------------|
| `camera`       | string | Optional  | `head` (default, color + depth) or `head_stereo` (left + right), or one stream: `head_color`, `head_depth`, `head_stereo_left`, `head_stereo_right`, `head_back_fisheye` (`head_center_fisheye` on older GDKs; back of the head), `head_left_fisheye` (left cheek), `head_right_fisheye` (right cheek), `hand_left`, `hand_right`, `hand_left_depth`, `hand_right_depth`, and on robots that have them `hand_{left,right}_{upper,lower}` and `hand_{left,right}_{upper,lower}_depth`. Names ending in `depth` are depth streams. |
| `timeout_ms`   | float  | Optional  | How long to wait for a frame (default `1000`). |
| `jpeg_quality` | int    | Optional  | Quality for frames the module encodes (default `85`). |
| `pcd_stride`   | int    | Optional  | Use every Nth depth pixel in each direction for point clouds (default `2`, about 64,000 points). |
| `max_depth_m`  | float  | Optional  | Drop points farther than this (default `10`). |
| `undistort`    | bool   | Optional  | Return color images undistorted (default `false`). See [Undistortion](#undistortion). |

## Undistortion

With `"undistort": true`, `get_images` resamples each color stream from the GDK's calibration into a
pinhole image with the same size, focal lengths and principal point, so the intrinsics `get_properties`
reports describe it with no distortion. Depth streams are returned unchanged.

The GDK reports every camera's distortion as OpenCV's eight coefficients (k1, k2, p1, p2, k3, k4, k5,
k6). The `*_fisheye` streams use the Kannala-Brandt fisheye model (OpenCV `cv2.fisheye`), whose k1..k4
the GDK puts in positions 0, 1, 4 and 5; every other camera uses OpenCV's rational model.

A pinhole image cannot show a fisheye's whole field of view. With the fisheye's own focal length
(about 472 px at 1920×1536) the undistorted image covers about 127° across, so the edges of the
fisheye view are cut off and corners that fall outside the raw image are black.

Undistorting decodes and re-encodes each frame: about 0.1 s for a 1920×1536 frame on an M-series Mac (more on the robot), on top of the
first frame, which also builds the pixel map.

## DoCommand

| Command   | Arguments    | Description |
|-----------|--------------|-------------|
| `info`    |              | Width, height, frame rate and intrinsics of each stream. |
| `latency` | `window_sec` | Maximum and average latency of the first stream over the window. |
| `frame_info` |            | Encoding, color format, bit depth, size and timestamp of each stream's latest frame, as the GDK reports them. |
| `probe`   | `timeout_ms` | Tries every camera stream the GDK knows and reports which deliver frames, with their format and intrinsics. |
