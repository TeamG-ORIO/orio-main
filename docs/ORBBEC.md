# Orbbec: the third camera

An **Orbbec Astra Pro Plus** (USB `2bc5:050f` colour + `2bc5:060f` depth, serial
`ACR6145002Y`), mounted about 1 m above the table looking straight down. It is wired in like
the Xtion: a ROS driver, opt-in bring-up, a snapshot script, and a calibration that places it
in arm 1's frame. Nothing in the pick or labelling pipeline uses it yet.

## Quick use

```bash
ORIO_ORBBEC=1 bash run_full_demo.sh      # or run_pickup-only.sh: also start the Orbbec
bash snap_orbbec.sh                      # one colour + depth picture -> logging/orbbec/<time>/
```

By hand, inside `orio_docker_container`:

```bash
source /home/ros_ws/src/git_packages/orbbec_ws/devel/setup.bash
roslaunch manipulation orbbec_only.launch        # gamma:=150 gain:=0 auto_exposure:=false
```

## Topics and frames

| Topic | What |
| --- | --- |
| `/orbbec/color/image_raw`, `.../camera_info` | 640x480 RGB, 30 fps. `camera_info` is our own lens calibration. |
| `/orbbec/depth/image_raw`, `.../camera_info` | 16UC1 millimetres, registered to the colour image in hardware (`orbbec_color_optical_frame`, same K). |
| `/orbbec/depth_registered/points` | XYZ cloud in `orbbec_color_optical_frame` (`point_cloud:=false` turns it off). |

TF: the driver publishes `orbbec_link` → `orbbec_color_optical_frame`; `orbbec_tf_publisher.py`
(started by the launch file) adds `panda_link0` → `orbbec_link` from the calibration, so
`panda_link0` → `orbbec_color_optical_frame` equals `manipulation/config/orbbec_tf.yaml`.

In Python, without ROS:

```python
from orbbec_geometry import OrbbecGeometry      # manipulation/src
g = OrbbecGeometry()
p = g.pixel_to_arm1(u, v, depth_m)              # arm 1's base frame, metres (undistorts)
q = g.arm1_to_arm2(p)                           # arm 2's, through orio_logging/config/cell.yaml
```

## Calibration

| File (`manipulation/config/`) | What |
| --- | --- |
| `orbbec_tf.yaml` | `panda_link0` (arm 1) → colour optical frame. Hand-eye, 27 captures, ±0.7 mm / 0.2° (1σ); expect 1–2 mm real accuracy. |
| `orbbec_rgb_intrinsics.yaml` | Lens at 2048x1536 (0.14 px RMS). |
| `orbbec_rgb_intrinsics_640x480.yaml` | The same lens at the driver's 640x480 (`export-intrinsics`). |
| `charuco_board_shape.yaml` | Measured shape of the printed board (it is ~3 mm out of flat). |

Check from a snapshot: the table comes out at +4.7 mm in arm 1's frame, flat to 6 mm, tilted
0.9°. Most of that tilt is the depth sensor's own factory calibration, not the hand-eye.

To redo it: `calibrate_cam.sh` (see `COMMANDS.md`). It reads the camera directly at 2048x1536,
so stop the driver first (`docker exec orio_docker_container pkill -f orbbec_only.launch`).
Then re-export the 640x480 file:
`python3 static_cam_calib.py export-intrinsics --size 640x480 --camera-name orbbec_color`.

## Driver

[OrbbecSDK_ROS1](https://github.com/orbbec/OrbbecSDK_ROS1), branch `main` (commit `fb43982`,
SDK 1.10.37). The newer `v2-main` and the image's openni2 driver do not support this camera.
It lives in its own catkin workspace, `src/git_packages/orbbec_ws` (git-ignored, mounted into
the container), so the orio image is unchanged. Build or rebuild it once per machine:

```bash
bash src/devel_packages/orio_bringup/orbbec/build_orbbec_driver.sh   # --clean to start over
```

The driver links `libdw`, which the image lacks; the build copies it into
`orbbec_ws/runtime_libs` and points the binaries at it.

## Quirks

- **Depth sensor missing after a power cycle.** The colour half enumerates but the depth half
  fails (`dmesg`: `usb 1-8.1 ... error -71`, "unable to enumerate"), and every driver then
  reports "no device". `lsusb | grep 2bc5` shows only `050f`. Fix: unplug and replug the
  Orbbec, ideally into a port on the PC itself. `orbbec_bringup` checks for this first.
- **Colour is 640x480 only through the driver.** It is the full 2048x1536 view scaled by
  1/3.2 (checked: scale 1.0009, 0.5 px), so the calibration applies unchanged.
- **Exposure.** The exposure-time value is ignored (driver and V4L2 alike). Fixed (manual)
  mode, set before the stream starts, stops white packaging blowing out; brighten with gamma
  (default 150) or gain. The camera remembers these until unplugged, so the launch file always
  sets both. Auto exposure clips bright packets (~6% of the image).
- **USB 2 on the same bus as the Xtion**, which is why it starts after the Xtion. If the Xtion
  starts flapping with the Orbbec on, try the Orbbec on another USB controller.
