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
It comes from the OAK's factory calibration (`device->readCalibration()`), at the sizes the node
configures; if the calibration cannot be read, the node logs an error and publishes no
`camera_info`.

- **Colour** is not rectified: CAM_A's intrinsics scaled to the ISP output, its distortion as
  `rational_polynomial` (the first 8 of depthai's 14 coefficients), identity R, P = [K | 0].
- **Left/right** are rectified on the OAK onto the right camera's intrinsics: both get CAM_C's
  intrinsics at the mono size, `plumb_bob` with zero distortion, identity R. The left camera is the
  reference (P[3] = 0); the right one has P[3] = −fx · baseline, the baseline being the length of
  the calibrated CAM_B → CAM_C translation. This is what `stereo_image_proc` expects.
- **Depth** is aligned to the rectified left camera (`setDepthAlign(RECTIFIED_LEFT)`; depthai's
  default would be the rectified right one), so its `camera_info` equals the left one.

The conversion lives in `src/camera_info.cpp` (no depthai) and `src/oak_calibration.cpp`
(depthai's `CalibrationHandler`, no device); both are unit-tested in `test/`.
