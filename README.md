# Lunabotics OAK-D Pro + RTAB-Map

Mapping stack for an OAK-D Pro with RTAB-Map, Nav2, AprilTag and Foxglove on ROS 2 Humble.
## Note
After cloning, you should just be able to run `/mapping.sh` as long as foxglove is installed (open foxglove on connection 8765)
## Install

Requires Ubuntu 22.04 with ROS 2 Humble and the Ubuntu Desktop terminal (`gnome-terminal`).

```bash
./install.sh
```

Then replug the camera and open a new terminal. `install.sh` copies the files to `~/` because that's
where `mapping.sh` looks for them, so rerun it after changing a file in this repo. If you edit the
copies in `~/`, copy those changes back here too.

## Run

Always start the stack with `~/mapping.sh`, the copy `install.sh` puts in your home folder. It
runs the installed copies in `~/` (`TagNavigator.py`, `apriltag_labels.py`,
`rtabmap_fast.launch.py`, ...). Running `./mapping.sh` from this repo also uses those `~/` copies,
so edits made here only take effect after you rerun `./install.sh` and then `~/mapping.sh`.
Running `mapping.sh` stops any stack that is already running, so it also restarts the stack
after an update.

```bash
~/mapping.sh                                   # handheld test, new map
HANDHELD=false CAM_Z=<height_m> ~/mapping.sh   # camera mounted on the rover
MAP=arena ~/mapping.sh                         # build ~/maps/arena.db (wipes that map first)
MAP=arena FRESH=false ~/mapping.sh             # keep adding to ~/maps/arena.db
MAP=arena LOCALIZE=true ~/mapping.sh           # drive on a saved map without changing it
VIZ=true ~/mapping.sh                          # also open the rtabmap_viz GUI (off by default)
TAG_SIZE=0.15 ~/mapping.sh                     # AprilTag black-square edge in meters (measure your print)
TAG_NAV=false ~/mapping.sh                     # don't start TagNavigator.py
TAG_ID=6 ~/mapping.sh                          # TagNavigator only drives to tag 6
```

## Foxglove

`install.sh` installs the Foxglove desktop app (`FOXGLOVE=false ./install.sh` skips it) and the
Button panel extension the layout uses. After `~/mapping.sh` is running:

1. Open Foxglove, **Open connection** -> **Foxglove WebSocket** -> `ws://localhost:8765`.
   From another computer on the same network, use `ws://<robot-ip>:8765`.
2. **Layouts** -> **Import from file** -> `foxglove/map_view_layout.json` in this repo.

Topics the layout shows:

| Topic | What |
|---|---|
| `/viz/cloud_map` | Colored map cloud for the 3D panel (display only, `foxglove_cloud:=false` turns it off) |
| `/mapPath` | Camera path |
| `/apriltag/markers` | Tag squares + "Tag N" labels (from `apriltag_labels.py`) |
| `/tag_nav/goal`, `/tag_nav/log` | TagNavigator's current goal and its log panel |
| `/oak/rgb/image_raw` | Camera image |

`mapping.sh` stops any mapping stack already running, including Nav2 and any ROS component container.

## Files

| File | Purpose |
|---|---|
| `mapping.sh` | Starts everything as tabs in one terminal window |
| `rtabmap_fast.launch.py` | Camera, IMU filter, odometry and SLAM nodes, with RTAB-Map parameters (explained in [`docs/rtabmap-parameters.md`](docs/rtabmap-parameters.md)) |
| `oak_fast.yaml` | Camera settings |
| `fastdds_shm.xml` | Sends images over shared memory to avoid dropped frames |
| `rtabmapGUI.ini` | rtabmap_viz view settings (`__HOME__` is filled in on install) |
| `apriltag_labels.py` | Tag markers + labels for Foxglove, tag positions in the Log panel |
| `TagNavigator.py` | Sends a Nav2 goal 0.8 m short of each AprilTag seen |
| `foxglove/map_view_layout.json` | Foxglove layout to import |
| `foxglove/extensions/` | Foxglove Button panel extension (Apache-2.0, Kamath Robotics), copied to `~/.foxglove-studio/extensions` |

## Reference results

Measured on an i7-8665U laptop with the full stack, using 720P stereo, before the switch to `400P`:
RGB and depth at 29.4 Hz, 69 ms frame age, odometry at 27.9 Hz. To compare on another machine:

```bash
ros2 topic hz /oak/stereo/image_raw
ros2 topic hz /odom
```

Testing so far has been handheld, not on the rover.

Package versions on the machine this was tuned on:

| Package | Version |
|---|---|
| `ros-humble-depthai-ros` | 2.12.2 |
| `ros-humble-rtabmap-ros` | 0.23.13 |
| `ros-humble-imu-filter-madgwick` | 2.1.6 |
| `ros-humble-nav2-bringup` | 1.1.20 |
| `ros-humble-apriltag-ros` | 3.4.0 |
| `ros-humble-foxglove-bridge` | 3.6.0 |
