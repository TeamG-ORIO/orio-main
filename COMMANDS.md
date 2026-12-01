<!--
  NOTE FOR ANYONE EDITING THIS FILE (people and AI assistants):
  Keep every command description very short and in simple, plain language.
  Say what the command does for the user. Use a few short sentences or bullets.
  Do not explain internals, and do not copy wording from the script's comments.
  Put details in the options table or in docs/, not here.
-->
# Commands Reference

Commonly used commands with usage examples. Run all commands from the repo root.

---

## `run_pickup-only.sh`

Starts the suction pick-and-place system in one terminal and picks items from the bin.
Press **Ctrl-C** to stop picking. The cameras, planner and robot connection keep running,
so the next run starts fast. To stop everything, run `bash stop_all.sh`.
Each run saves a log to `logging/dexnet_pnp/<timestamp>.log`.

Before the first run, build the planner image:

```bash
docker build -t orio/suction:latest - < src/devel_packages/orio_bringup/docker/Dockerfile.suction
```

- When the bin is empty, the arm goes home and asks you to refill it. Press Enter to go on, or `q` to finish.
- Each grasp saves a picture to `logging/dexnet_pnp/<timestamp>.affordance/` showing where it chose to pick and why.
- Each run is also recorded for the `rerun` viewer in `logging/rerun/<timestamp>/` (see `docs/LOGGING.md`).

**Base command:**

```bash
bash run_pickup-only.sh
```

| Option | Description |
| --- | --- |
| `--vacuum` | Turn on real suction. |
| `--no-vacuum` | No suction; test run only (default). |
| `--auto` | Pick without asking each time. |
| `--confirm` | Ask before each pick: Enter to pick, `r` to try another grasp (default). |
| `--straight-down` | Always move straight down to the item. |
| `--offset-x M`, `--offset-y M` | Move every pick by this many metres. Use it if the cup always lands off by the same amount. |
| `--min-q Q` | Lowest grasp score (0 to 1) to accept. Default 0.10 (DexNet: 0.30). |
| `--planner NAME` | `suction` (default) or `dexnet` (see `docs/DEXNET.md`). |
| `--no-affordance` | Do not save the grasp pictures (a bit faster). |
| `--no-logging` | Do not record this run. |
| `--live` | Also show the recording in an open `rerun` viewer. |
| `--fresh` | Stop everything first and start from scratch. |
| `ORIO_ORBBEC=1` (set before the command) | Also start the Orbbec, the third camera (`docs/ORBBEC.md`). |
| `-h`, `--help` | Show help and exit. |

**Examples:**

```bash
bash run_pickup-only.sh --vacuum --auto --straight-down
bash run_pickup-only.sh --vacuum --offset-y -0.015   # cup lands 1.5 cm too high
```

---

## `run_orbbec_pick.sh`

Picks items off the table under the Orbbec camera and drops them in the output box. No grasp
model: it compares the table with a picture of it empty and picks the middle of whatever is
new. A first step towards picking up items the arm dropped.

- The first run asks you to clear the table and takes the empty picture. It is reused after
  that; take a new one with `--new-reference` if the light or the camera changed.
- With nothing on the table it asks you to put an item down (`n` retakes the empty picture).
- Each scan saves a picture of what it found to `logging/orbbec_pick/<timestamp>.scans/`.
- Ctrl-C stops picking; the camera and robot connection keep running. `bash stop_all.sh` stops everything.

**Base command:**

```bash
bash run_orbbec_pick.sh
```

| Option | Description |
| --- | --- |
| `--vacuum` | Turn on real suction. |
| `--no-vacuum` | No suction; test run only (default). |
| `--confirm` | Ask before each pick: Enter to pick, `r` to look again (default). |
| `--auto` | Pick without asking, and keep watching an empty table instead of asking. |
| `--once` | Stop after one pick. |
| `--new-reference` | Take a new picture of the empty table first. |
| `--offset-x M`, `--offset-y M` | Move every pick by this many metres. |
| `--z-offset M` | Raise (or, negative, lower) every pick by this many metres. |
| `--no-logging` | Do not record this run. |
| `--fresh` | Stop everything first and start from scratch. |
| `-- ...` | Pass the rest to `orbbec_pick.py`, e.g. `-- --min-area 400` (see its `--help`). |
| `-h`, `--help` | Show help and exit. |

**Examples:**

```bash
bash run_orbbec_pick.sh --new-reference          # first time
bash run_orbbec_pick.sh --vacuum --once
```

---

## `run_full_demo.sh`

Runs the full demo in one terminal: arm 1 picks items from the bin with the new grasp
network and moves them through the label zones to the output box, while arm 2 applies
labels. A window asks for the item and expiry first: pick the item from the list, or
choose **Other…** to type a new one.
Press **Ctrl-C** to stop the run; the stack stays up for the next run (shared with
`run_pickup-only.sh`). To stop everything, run `bash stop_all.sh`.
Each run saves a log to `logging/demo/<timestamp>.log`.

- Needs both robots on: iam-doc (arm 1) and iam-luisa (arm 2). It unlocks both arms
  at the start (they move slightly); `--no-unlock` skips this.
- Uses the ZED for label placement. If it won't start, replug it or use `--no-zed`.
- The item list comes from abuela's inventory. Each label is saved on this PC; to send
  labels to abuela, click **PUSH TO MASTER** in the inventory window and tick the ones you want.
- Puts the label on the top item in a zone, and arm 1 picks a labelled item at the middle
  of that top item. After every zone pick arm 1 waits about half a second while the zone is
  looked at again: only that look decides if another item is there. If one is, the zone goes
  back to be labelled; if not, the zone is empty.
- Measures how high to put the label with Fast-FoundationStereo on the ZED's two images
  (the ZED's own depth is off). Build its image once:
  `docker build -t orio/ffs-ros:latest - < src/devel_packages/orio_bringup/docker/Dockerfile.ffs`
- If an arm fails mid-run, a recovery panel replaces the map on the dashboard; the other
  arm keeps going. It shows what went wrong, the suction, arm and zones now with buttons to
  change them, and the steps the arm can continue from (one marked RECOMMENDED). Without
  the dashboard (`--no-dashboard`, or it was closed) a separate recovery window opens.
- If arm 1 drops an item on the way to a label zone or the output box (the suction falls to
  open air, about 600; a weak seal that still holds the item doesn't count), it finishes the move
  it is in (smoothly, 2-3 s at most) and stops. Arm 2 stops and goes to labelling safe (if
  it isn't there already) while arm 1 goes straight home, and all three cameras look for the item on the table. Arm 1 picks it up,
  takes it straight to the waypoint nearest where it was going, and carries on from there. Items in the input zone are ignored, unless one
  sticks at least a quarter out of it and is the only item seen. The label zones are left
  alone, except the one arm 1 was putting the item into or taking it from (not if that zone
  had other items in it too). Of several
  items, the one nearest where it was dropped is picked. If it is not on the table, the
  label zones are checked; an item from the bin that is in neither is taken to be back in
  the bin. If none of that works, the recovery panel opens. Each camera compares the table
  with its saved picture of it empty (`logging/table_ref/reference/`). Each search saves a
  picture to `logging/demo/<timestamp>.drops/`.
- If 5 scans of the bin in a row find no grasp, arm 1 scans once more, this time ignoring the
  access score (whether something lies on the item) and only picking from the top of the pile.
  If that finds nothing either, the bin counts as empty.
- When the bin is empty, arm 1's card says so and arm 1 only takes labelled items to the
  output. Refill the bin, then click **ITEMS ADDED** on the dashboard's input bin: the item
  window opens, and arm 1 starts picking once you confirm the item and expiry.
- **CHANGE ITEM** (top of the dashboard, beside the item) pauses both arms and opens the
  item window. **Use this item** resumes with the new item; **Keep current item** resumes
  unchanged. Items already picked or waiting in a zone keep the details they were picked with.
- A dashboard window shows both arms and both label zones live, plus the latest grasp
  (with its score) and label placement pictures. A red bar says why a grasp was turned
  down. Click a picture to enlarge it.
- Each run saves its grasp pictures to `logging/demo/<timestamp>.affordance/` and its label
  pictures to `logging/demo/<timestamp>.labels/`, each with a folder of the camera images it
  used. Nothing is saved under `orio_perception/` any more.
- Each arm's card shows its brakes and any Desk error, with one brake button: **UNLOCK &
  PRIME** while that arm is locked, **LOCK** while it is unlocked (and still).
- **INTERVENE** on an arm's card stops both arms after their current move and opens that
  arm's recovery panel, where you choose what it does next. Both arms carry on when you
  resume from it.
- To swap items in the bin, press **Pause** on the dashboard (or Space). Both arms finish
  their move and stop. Anything an arm holds stays held. Press **Resume** when done. If
  arm 1 had already chosen an item in the bin, it chooses again.
- **E-STOP** on the dashboard is the same as Ctrl-C: both arms stop at once. This is not
  the robots' own e-stop button.
- **SHUTDOWN** on the dashboard ends the run cleanly: both arms finish their move, go home,
  and the suction turns off (a held item drops at home).

**Base command:**

```bash
bash run_full_demo.sh
```

| Option | Description |
| --- | --- |
| `--no-vacuum` | No suction; test run only. |
| `--confirm` | Ask before each bin pick: Enter to pick, `r` to try another grasp. |
| `--no-label-vacuum-check` | Do not check the label cup; go on as if a label was picked up. |
| `--no-label-suction` | Never turn on the label cup and do not check it. Arm 2 still makes all its moves. |
| `--no-pnp-vacuum-test` | Do not check the pick cup; go on as if the item was picked up. |
| `--pnp-release-s S` | How long arm 1 waits with its cup off when it drops an item, before moving away (default 0.4). Arm 2 is not affected. |
| `--ik-alternatives N` | If the arm cannot safely reach the planned grasp, try the next best grasp, up to N times (default 4; 0 = give up at once). |
| `--pick-retries N` | If a pick misses, try a new grasp up to N times before asking you on the dashboard (default 2; 0 = ask at once). |
| `--no-drop-recovery` | Do not look for a dropped item; ask you on the dashboard instead. The Orbbec is not started. |
| `--drop-new-reference` | Take new pictures of the empty table with all three cameras at the start (both arms home; clear the table first). |
| `--drop-pick-retries N` | If picking up a dropped item misses, look and try again up to N times (default 1). |
| `--drop-offset-x M`, `--drop-offset-y M` | Move every pick of a dropped item by this many metres. |
| `--pnp-vacuum-min N` | Raw vacuum reading that counts as holding an item (default 800). Open air reads about 600, a good seal over 1000. |
| `--skip-item-setup` | Skip the item window; use `test_item`, expiring in 7 days. |
| `--straight-down` | Always move straight down to the item. |
| `--speed X` | Run every arm move X times faster (default 1). Long moves are kept slow enough to stay safe. |
| `--settle-s S` | Wait this long after each arm move before the next one (default 0 = no wait). |
| `--no-flat-pick` | Pick from the bin with the old arm positions. By default arm 1 keeps joints 3 and 5 near 0 (less twisted) and turns the wrist as little as it can. A grasp it can't reach that way is skipped and the bin scanned again. |
| `--offset-x M`, `--offset-y M` | Move every pick from the input bin by this many metres (default x 0.01, y -0.07). |
| `--label-offset-x M`, `--label-offset-y M` | Move where arm 2 puts the label by this many metres (arm 2's directions; default x 0, y 0.01). |
| `--zone-pick-offset-x M`, `--zone-pick-offset-y M` | Move where arm 1 picks in a label zone by this many metres (arm 1's directions, like `--offset-x/y`; default x 0.01, y -0.01). |
| `--min-q Q` | Lowest grasp score (0 to 1) to accept. Default 0.10 (DexNet: 0.30). |
| `--planner NAME` | `suction` (default) or `dexnet` (see `docs/DEXNET.md`). |
| `--checkpoint TAG` | Which grasp network to use (a run tag or a file path). |
| `--no-zed` | Run without the ZED. Labels cannot be placed. |
| `--no-zone-rescan` | Do not look at a label zone again after arm 1 picks from it. |
| `--no-rfid` | Do not start the RFID inventory node or register labels. |
| `--no-inventory` | Do not open the inventory window. |
| `--no-dashboard` | Do not open the dashboard window. |
| `--no-unlock` | Do not unlock the arms at the start. |
| `--no-affordance` | Do not save the grasp pictures (a bit faster). The dashboard then shows no grasp picture. |
| `--no-logging` | Do not record this run. |
| `--live` | Also show the recording in an open `rerun` viewer. |
| `--fresh` | Stop everything first and start from scratch. |
| `ORIO_ORBBEC=0` (set before the command) | Do not start the Orbbec (no dropped-item search). |
| `-h`, `--help` | Show help and exit. |

**Examples:**

```bash
bash run_full_demo.sh                                              # the real demo
bash run_full_demo.sh --no-zed                                     # picking only, no labelling
bash run_full_demo.sh --no-label-vacuum-check --skip-item-setup   # test without labels
bash run_full_demo.sh --offset-y -0.065 --offset-x 0.0 --no-rfid --no-label-vacuum-check
```

---

## `stop_all.sh`

Stops everything `run_pickup-only.sh` or `run_full_demo.sh` started: cameras,
planner, both robot connections and containers. Turns the suction off first if a run is
still going.

```bash
bash stop_all.sh
```

---

## `mark_input_zone.sh`

Opens a window showing the table from above (all three cameras) where you outline two areas
for `run_full_demo.sh`'s search for a dropped item:

- **Table**: only the table is searched. Everything outside it (the floor, the bench beside
  the table, anything lying there) is ignored. Not marked: the whole picture is searched.
- **Input zone**: items inside it are ignored. Not marked: DexNet's pick area rectangle.

DexNet's pick area itself does not change. Needs the stack running.

```bash
bash mark_input_zone.sh           # on the saved picture of the empty table
bash mark_input_zone.sh --live    # on a new picture from the cameras
```

Choose **Table** or **Input zone** at the top. Click to add a corner (click on an edge to add
one there), drag a corner to move it, right-click a corner to remove it, then **Save both**.
Saves to `src/devel_packages/orio/table_area.yaml` and `input_zone.yaml`; the next run uses
them.

---

## `grasp_test.sh`

Tests the grasp network on the robot without suction. It takes a camera picture, finds one
grasp, and shows it on the picture. Press Enter and the arm moves to that spot. Press Enter
again and the arm goes home, then it plans the next grasp. Type `r` to plan again or `q` to quit.
It starts only what it needs. The camera stays on after you quit, so the next run uses it
straight away. `bash stop_all.sh` turns it off.

Everything is saved in `data/grasp_test/<timestamp>/`: a picture of each grasp, a picture
of where the arm went, the numbers for each try (`rounds.jsonl`) and the terminal output.

```bash
bash grasp_test.sh
```

| Option | Description |
| --- | --- |
| `--no-arm` | Only find and draw grasps. The robot is not used. |
| `--hover` | Stop 10 cm above the grasp instead of touching it. |
| `--straight-down` | Always come straight down. |
| `--offset-x M`, `--offset-y M` | Move every grasp by this many metres before the arm goes there. |
| `--min-q Q` | Lowest grasp score to try (default 0.30). |
| `--max-tilt-deg D` | Steepest grasp to try (default 35). |
| `--checkpoint TAG` | Which network to use (default `seg_v1`). |

```bash
bash grasp_test.sh --no-arm    # check the grasps first
bash grasp_test.sh --hover     # then let the arm go above them
```

---

## `snap_xtion.sh`

Saves one picture of what the Xtion camera sees right now. If a camera stack is already
running (for example a `run_pickup-only.sh` or `run_full_demo.sh` session in another
terminal) it uses that. Otherwise it starts only what the picture needs: the ROS 1 master
container, `orio_docker_container` and the Xtion driver. It takes the picture and then
stops **what it started**, leaving anything that was already running alone. A cold start
takes about ten seconds. The grab itself runs inside the perception container because the
host has no ROS 1 Python, and the files come out owned by you.

**Base command:**

```bash
bash snap_xtion.sh
```

| Option | Description |
| --- | --- |
| `[outdir]` | Where to save. Default: `logging/xtion/<timestamp>/`. |
| `--keep` | Leave the master, container and camera running afterwards (e.g. to take several pictures in a row). |
| `-h`, `--help` | Print the usage header and exit. |

**Examples:**

```bash
bash snap_xtion.sh                  # -> logging/xtion/20261005_192832/color.png
bash snap_xtion.sh ~/scenes/bin_a   # pick the folder yourself
bash snap_xtion.sh --keep           # first of several: later runs reuse the camera
```

Each run writes `color.png` (the RGB snapshot) and, next to it, `color.npy`, `depth.npy`
and `K.npy`, which is the scene format `live_affordance.py` and `compare_dexnet_methods.py`
read. It prints how much of the depth image was valid and the median range, which is a
quick way to tell whether the camera is actually seeing the bin. If the Xtion does not
start after five tries it says so and stops; see `docs/TROUBLESHOOTING.md` for the
camera's known start-up failure.

---

## `snap_orbbec.sh`

Saves one picture of what the Orbbec (the third camera) sees: colour and depth. Like
`snap_xtion.sh`, it uses the running stack if there is one, otherwise it starts only what it
needs and stops it again afterwards. See `docs/ORBBEC.md`.

**Base command:**

```bash
bash snap_orbbec.sh
```

| Option | Description |
| --- | --- |
| `[outdir]` | Where to save. Default: `logging/orbbec/<timestamp>/`. |
| `--keep` | Leave the camera and containers running afterwards. |
| `-h`, `--help` | Print the usage header and exit. |

Each run writes `color.png`, `preview.png`, `color.npy`, `depth.npy` (metres), `K.npy` and
`T_arm1_cam.npy` (where the camera is, in arm 1's frame).

---

## `snap_label_zones.sh`

Saves pictures (colour and depth) of the two label zones for testing the label perception
offline. You place items in both zones by hand and press Enter; it takes one picture, then
asks for the next setup. No arm moves. It starts the ZED and the stereo depth if they are
not running and leaves them running.

**Base command:**

```bash
bash snap_label_zones.sh
```

| Option | Description |
| --- | --- |
| `--single` | One item in each zone, any items. No names asked; it keeps going until you quit. Without it: two overlapping items in each zone, 10 pictures per item type. |
| `--setups N` | Pictures per item type (not with `--single`). Default: 10. |
| `--items a,b,c` | Item type names up front (not with `--single`). Without it the script asks for each name. |
| `[outdir]` | Where to save. Default: `logging/label_zones/`. |

While it runs: Enter takes a picture, `u` removes the last one, `n` moves to the next item
type, `q` quits. Run it again later and it carries on from what is already saved.

Pictures go to `<outdir>/double/<item>/setup_NN/`, or `<outdir>/single/setup_NN/` with `--single`. Look at `preview.png`
there to check a picture; `zone1.png` and `zone2.png` are the two zones on their own.

---

## `reset_robot.sh`

Resets both arms to their home joints, robot 1 first, then robot 2. Brings up only what
the reset needs (the ROS1 master container, the control PCs, `orio_docker_container`), then
tears down **what it started**; anything already running is reused and left alone. Ctrl-C
at any point runs the teardown.

**Base command:**

```bash
bash reset_robot.sh
```

| Option | Description |
| --- | --- |
| `--robot N` | Reset one arm only: `1` = iam-doc, `2` = iam-luisa (also `-1` / `-2`). Default: both. |
| `--unlock` | Open the brakes first via `lock_arms.py --unlock N` (arm moves slightly). |
| `--pose` | Use `reset_pose()` instead of `reset_joints()`. |
| `--keep` | Leave roscore, the container and the control PCs up afterwards (e.g. before a demo run). |
| `--open-gripper` / `--close-gripper` | Also open/close the Franka Hand (robot 1 with a hand only; skipped by default). |
| `-h`, `--help` | Print the usage header and exit. |

**Examples:**

```bash
bash reset_robot.sh --unlock            # locked arms: unlock both, then reset
bash reset_robot.sh --robot 2 --keep    # reset robot 2 only, leave the stack running
```

Robot 1's control PC output goes to `logging/reset/<timestamp>.robot1.control_pc.log`.

---

## `lock_arms.py`

Locks or unlocks the Franka joint brakes via the Desk web API. Runs over ssh on each
control PC. **Locks both robots by default**; pass `--unlock` to open the brakes instead
(the arm will move slightly when unlocked).

Before unlocking, it checks Desk's Settings -> End-Effector and switches it to "Other"
if it is anything else (for example "Franka Hand"). That switch keeps the current mass,
centre of mass, inertia and transform, and it restarts the robot, so the unlock takes a
minute or two longer that one time. Already "Other": nothing changes.

Desk credentials load automatically from `.env.local` (git-ignored) — see the script's
docstring if it's missing on a fresh clone.

During `run_full_demo.sh` you can also use the dashboard's **UNLOCK & PRIME** and
**LOCK** buttons instead.

**Base command:**

```bash
python3 src/devel_packages/orio_bringup/lock_arms.py
```

| Argument / Option | Description |
| --- | --- |
| `[robots ...]` | Robot numbers to act on (`1`, `2`); default is all robots. |
| `--unlock` | Open the brakes instead of closing them (arm moves slightly). Sets the end effector to "Other" first if needed. |
| `--end-effector-status` | Only print which end effector Desk has selected. Touches nothing. |
| `--status` | Only print whether the brakes are open and any active errors. Touches nothing. |
| `-h`, `--help` | Show help and exit. |

**Examples:**

```bash
python3 src/devel_packages/orio_bringup/lock_arms.py 1          # lock robot 1
python3 src/devel_packages/orio_bringup/lock_arms.py --unlock 1 # unlock robot 1
python3 src/devel_packages/orio_bringup/lock_arms.py --end-effector-status 1   # just report it
```

---

## `calibrate_cam.sh`

Finds where a fixed camera (by default the Orbbec) sits relative to arm 1. You mount the
printed ChArUco board on arm 1 and move the arm by hand. The tool takes pictures on its own
whenever the arm is still in a new pose, then works out the camera's position. Run the
steps in order. Close any other program using the camera (such as an `ffplay` preview) first.

**Base command:**

```bash
bash calibrate_cam.sh <step> [options]
```

| Step / Option | Description |
| --- | --- |
| `board` | Write the board to print: `logging/calib/board/*.pdf`. Print at 100%. |
| `intrinsics` | Step 1: hold the board in front of the camera in many places and angles. Saves the lens settings. |
| `handeye` | Step 2: board on arm 1, arm in guide mode. Saves `manipulation/config/<name>_tf.yaml`. |
| `verify --session <dir>` | Step 3: live check of the result while you move the arm. |
| `solve --session <dir>` | Recompute a saved step 2, e.g. `--drop 3,17` to leave out bad pictures. |
| `--square <mm>` | The square size you measured on your print (default 30). |
| `--name <name>` | Camera name for the output files (default `orbbec`). |
| `--device`, `--size`, `--topic` | Which camera feed to read (default `/dev/video0` at 2048x1536). |

**Examples:**

```bash
bash calibrate_cam.sh board
bash calibrate_cam.sh intrinsics --square 29.9
bash calibrate_cam.sh handeye --square 29.9
bash calibrate_cam.sh verify --session logging/calib/orbbec/handeye_20261120_160000
```
