Just install a bunch of dependencies, perhaps including these:


```
sudo apt-get install libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev libgstreamer-plugins-bad1.0-dev gstreamer1.0-plugins-base gstreamer1.0-plugins-good gstreamer1.0-plugins-bad gstreamer1.0-plugins-ugly gstreamer1.0-libav gstreamer1.0-tools gstreamer1.0-x gstreamer1.0-alsa gstreamer1.0-gl gstreamer1.0-gtk3 gstreamer1.0-qt5 gstreamer1.0-pulseaudio
```
Without the GStreamer dev packages (e.g. on a desktop, to run the unit tests), build with
`--cmake-args -DWITH_GSTREAMER=OFF`; `mjpeg_node` then decodes with `cv::imdecode`. On the robot
GStreamer stays required (ADR 0004 in pilsbot_vscode_ws).

## `mjpeg_node` topics

| Image | `camera_info` | `frame_id` |
| --- | --- | --- |
| `/camera/color/image_raw/compressed`, `/camera/color/image_raw` (`enable_raw_decode`) | `/camera/color/camera_info` | `<tf_prefix>_rgb_camera_optical_frame` |
| `/camera/left/image_rect/compressed` | `/camera/left/camera_info` | `<tf_prefix>_left_camera_optical_frame` |
| `/camera/right/image_rect/compressed` | `/camera/right/camera_info` | `<tf_prefix>_right_camera_optical_frame` |
| `/camera/stereo/depth` (`enable_depth`) | `/camera/stereo/camera_info` | `<tf_prefix>_left_camera_optical_frame` |

Each `camera_info` carries the header of the image it belongs to (same stamp, same `frame_id`).
All images are stamped with their **capture time** (`ImgFrame::getTimestamp()`, the host's steady
clock synchronised with the OAK), mapped to ROS time with a fixed offset. The offset is re-read on
every colour frame and only moved when the ROS clock has run more than 1 ms away (NTP step, drift).
So the left, right and depth images of one stereo frame get the same stamp, although they arrive on
different threads. Whether the two mono sensors' capture times are bit-identical is not known
yet, so consumers of the stereo pair (`stereo_image_proc`, `perception.launch.py`) should use
approximate sync.

The `camera_info` comes from the OAK's factory calibration (`device->readCalibration()`), at the sizes the node
configures; if the calibration cannot be read, the node logs an error and publishes no
`camera_info`.

- **Colour** is not rectified: CAM_A's intrinsics scaled to the ISP output, its distortion as
  `rational_polynomial` (the first 8 of depthai's 14 coefficients), identity R, P = [K | 0].
- **Left/right** are rectified on the OAK onto the right camera's intrinsics: both get CAM_C's
  intrinsics at the mono size, `plumb_bob` with zero distortion, identity R. The left camera is the
  reference (P[3] = 0); the right one has P[3] = −fx · baseline, the baseline being the length of
  the calibrated CAM_B → CAM_C translation. This is what `stereo_image_proc` expects.
- **Depth** is aligned to the rectified left camera (`setDepthAlign(RECTIFIED_LEFT)`; depthai's
  default would be the rectified right one), so its `camera_info` equals the left one. This is
  checked on the hardware with the default `lr_check:=true` only; depthai does not document
  whether the left alignment also holds without the LR check, so treat `lr_check:=false` as
  unsupported until it has been checked the same way.

**Assumption, checked only on the hardware:** the intrinsics at the published size come from
depthai's `getCameraIntrinsics(socket, width, height)`, which scales the calibrated intrinsics to
the width and centre-crops the rest. That matches the sensor mode only if the mode scales and
centre-crops the calibrated image the same way. Two cases where it matters:

- Mono on the OAK-D Lite: the OV7251 is calibrated at 640×480; the default 400p is assumed to be
  its centre, so cy moves up by 40 px (pinned in `test/test_oak_calibration.cpp`).
- Colour: if the calibration is stored at the full IMX214 4208×3120 but the 1080p mode is binned
  from a 3840-wide crop, fx at 1280×720 is about 9 % too small (e.g. 943 instead of 1033).

The node logs the calibrated sizes and the resulting fx/cy at start-up. A checkerboard
calibration of the colour image and of a rectified mono image at 400p tells whether the
assumption holds (hardware test in PR #5).

The conversion lives in `src/camera_info.cpp` (no depthai) and `src/oak_calibration.cpp`
(depthai's `CalibrationHandler`, no device); both are unit-tested in `test/`.
