# Orbbec: the third camera

An **Orbbec Astra Pro Plus** (USB `2bc5:050f` colour + `2bc5:060f` depth, serial
`ACR6145002Y`), mounted about 1 m above the table looking straight down. It is wired in like
the Xtion: a ROS driver, opt-in bring-up, a snapshot script, and a calibration that places it
in arm 1's frame. The full demo uses it to find an item arm 1 dropped (below), and
`run_orbbec_pick.sh` tests that pick on its own.

## Quick use

```bash
bash run_full_demo.sh                    # starts it (lost-item recovery); ORIO_ORBBEC=0 does not
ORIO_ORBBEC=1 bash run_pickup-only.sh    # also start the Orbbec there
bash snap_orbbec.sh                      # one colour + depth picture -> logging/orbbec/<time>/
```

By hand, inside `orio_docker_container`:

```bash
source /home/ros_ws/src/git_packages/orbbec_ws/devel/setup.bash
roslaunch manipulation orbbec_only.launch        # gamma:=150 gain:=0 auto_exposure:=false
```

## Picking with it

`run_orbbec_pick.sh` (`src/devel_packages/orio/orbbec_pick.py`) picks items off the table
without a grasp model. With the arm at home it compares the scene with an empty-table
reference (`logging/orbbec_pick/reference/`, also taken with the arm home): a pixel counts as
an item if its colour changed (Lab distance, lightness at half weight) or it rose more than
8 mm above the reference table. Shadows (darker, same hue, still at table height) and anything
over 15 cm tall (the arm, the hose, a hand) are ignored. The largest blob whose centroid falls
in the pick region is picked straight down at that centroid, at the median height of the item
around it. Then the arm drops it like `dexnet_pnp.py` does (via `L2_INTER` to `OUTPUT2`).

The pick region (arm 1, metres): x 0.05–0.75, y −0.15–0.50, 0.25–0.78 m from the base. It
can be changed with `-- --x-min ...` etc. Rerun a saved scan offline:
`python3 src/devel_packages/orio/orbbec_detect.py <reference_dir> <scan_dir> out.png`
(`orbbec_detect.py` has no ROS dependency).

## Lost items in the full demo

`full_sequence.py` (`RecoverDrop`). While arm 1 carries an item (bin to label zone, label
zone to output), its moves watch the pick cup: once it reads empty for 0.3 s (no has-item
and raw at or below `--pnp-vacuum-min`), the move is cancelled and arm 1 stops where it is.
The vacuum check on arrival (before the drop in a zone or the output box) still applies.

1. The cup goes off. Arm 2 stops its move at once and goes home (a move at contact, e.g. pressing a label,
   is finished first; between moves it stops at its next pause point). Arm 1 moves it
   there and, afterwards, back to where it stopped, where it finishes that move. Then arm
   1 goes straight home from where it stopped.
2. The Orbbec compares the table with the saved empty-table picture,
   `logging/orbbec_pick/reference/` (taken by `run_orbbec_pick.sh`, arm home).
   `--drop-new-reference` takes a new one at start-up, both arms home; so does a run
   with none saved.
   Pick region: as above but y ≥ −0.10 (off the input bin), 0.35 m or more from the base
   (the closest arm 1 can pick straight down at the table), and nothing within 15 cm of
   a taught label-zone position (that is the label zones' business). An item with its
   centroid outside the region but at least a quarter of it inside is picked at the
   centroid of the part of its mask inside the region (shaded yellow in the picture).
   More than three quarters outside: "beyond the recovery zone", and the panel opens.
   Only the largest change that looks like an item counts (at least ~33 cm², and changed
   in colour, not only in height: a height-only change is the table mat, a wrinkle or
   depth drift since the reference). Nothing smaller is picked in its place.
   The blue pneumatic tube on arm 1 never counts: thin blue structures (under ~15 px
   wide) are left out both where the tube is now and where it was in the reference. A
   wider blue area (an item in blue packaging) still counts.
3. Found: arm 1 picks it at its centroid, goes home with it, arm 2 goes back, and arm 1
   carries on: to a label zone (an item from the bin) or to the output (a labelled item;
   the zone it came from is looked at again as after any zone pick). From home it goes
   through only the waypoint nearest the destination: zone B is home → L2_INTER → zone B
   (not L1_INTER → L2_INTER); zone A (L1_INTER) and the output (L2_INTER) are unchanged.
   A pick that comes up empty is retried `--drop-pick-retries` times.
4. Not on the table: the label zones are looked at (ZED). A labelled item back in its zone
   is picked from there again; an item from the bin in an empty zone is labelled there.
   An item from the bin seen nowhere is taken to be back in the bin.
5. Anything else (not found, the pick keeps missing, the picture no longer matches the
   table) opens arm 1's recovery panel for the state that lost the item.

Each look is saved to `logging/demo/<stamp>.drops/look_NNN.png` (+ the raw frames).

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
