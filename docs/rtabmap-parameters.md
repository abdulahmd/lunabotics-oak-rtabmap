# RTAB-Map parameters

The settings that make mapping work with the OAK-D Pro, and why each was chosen. They are set in
[`rtabmap_fast.launch.py`](../rtabmap_fast.launch.py) and [`oak_fast.yaml`](../oak_fast.yaml);
the comments there have the details. The most important settings come first in each group.

## 1. Stack structure (not RTAB-Map parameters)

| Change | Why |
|---|---|
| Odometry (`rgbd_odometry`) and SLAM (`rtabmap`) run as **separate processes** | The stock depthai launch loads camera, odometry and SLAM into one single-threaded container, so they shared one CPU thread |
| **IMU through a Madgwick filter** (`imu_filter_madgwick`, `use_mag: false`, `world_frame: enu`) feeding odometry, with `wait_imu_to_init: true` | The OAK-D Pro IMU gives only raw accel/gyro; Madgwick adds the orientation RTAB-Map needs, and it keeps tracking through fast turns |
| TF tree `map → odom → base_link → oak` (`frame_id: base_link`, camera `parent_frame: base_link`) | The frame tree Nav2 expects |
| Fast DDS shared-memory transport ([`fastdds_shm.xml`](../fastdds_shm.xml)) | The default transport dropped RGB frames; RGB went from 13 to 18 Hz in testing |
| CPU governor set to `performance` (`powerprofilesctl`, in `mapping.sh`) | The laptop's powersave mode throttles the CPU and slows odometry |

## 2. Camera ([`oak_fast.yaml`](../oak_fast.yaml))

| Parameter | Value | Why |
|---|---|---|
| RGB `i_resolution` + ISP scale `1/3` | 1080P → **640×360 @ 30 fps** | Small images make odometry fast and cut USB traffic. The stock setting was 720p @ 10 fps |
| `left/right.i_resolution` | **`'400P'`** | Plain `'400'` is rejected and silently falls back to 720P. 400P halves frame age (64 → 30 ms) and sees closer (~0.35 m instead of 0.7 m) |
| Stereo post-filters (speckle / spatial / threshold / temporal) | **off** | They run on the OAK's small CPU. With all three on, depth dropped from 30 Hz to 2 Hz with frames 1.4 s old |
| `i_depth_filter_size` / `i_stereo_conf_threshold` / `i_lrc_threshold` | 5 / 200 / 5 | Filtering in the stereo hardware instead, which doesn't load the CPU: median filter, stricter confidence, stricter left-right check |
| `i_enable_sync`, `i_synced` | true | RGB and depth synced on the device, so their timestamps match |
| `r_auto_exposure_limit` | 3000 µs | Less motion blur in turns |
| `i_laser_dot_brightness` | 800 | IR dots add texture for stereo depth on flat regolith; the RGB camera's IR-cut filter keeps the dots out of the image odometry uses |
| `i_depth_preset`, `i_subpixel`, `i_lr_check`, `i_align_depth` | HIGH_ACCURACY, true, true, true | Depth quality, with depth aligned to the RGB image |
| `rectify_rgb` (launch) + `Rtabmap/ImagesAlreadyRectified: false` | false | RTAB-Map undistorts the image itself, which is cheaper than a separate rectify step |

## 3. Visual odometry (`rgbd_odometry`)

| Parameter | Value | Why |
|---|---|---|
| `Odom/ResetCountdown` | **30** | Reset only after about 1 s of lost frames. At 1, every bad frame threw the local map away: one run had 33 resets in 58 s and up to 60° of drift |
| `Vis/CorGuessWinSize` | **80** | A 90°/s turn moves features about 40 px per frame, which is the default window. Widening it keeps matches through turns |
| `Vis/PnPReprojError` | **3** | The RGB sensor is rolling shutter, and turning skews the image past the default 2 px allowance |
| `Odom/Strategy` | 0 (frame-to-map) | The local feature map survives turns better |
| `Odom/GuessMotion` | true | Predicts motion to help matching |
| `Vis/FeatureType` | 6 (GFTT/BRIEF) | Fast |
| `Vis/CorType` | 0 (feature matching) | Optical flow (1) isn't supported with frame-to-map; RTAB-Map silently fell back to 0 anyway |
| `Vis/MaxFeatures`, `GFTT/MinDistance`, `GFTT/QualityLevel` | 1000, 5, 0.001 | Many features, spread across the image |
| `Vis/DepthAsMask` | false | Also uses features with no valid depth, such as walls and far-away points |
| `Vis/MaxDepth` | 6.0 | OAK depth beyond about 6 m is noisy and caused fake roll/pitch swings |
| `Vis/MinInliers` / `Vis/InlierDistance` | 15 / 0.05 | Rejects weak matches. An earlier map had single-frame jumps of 1 m / 15° |
| `OdomF2M/MaxSize` | 2000 | Size of the local feature map |
| `OdomF2M/BundleAdjustment` | 0 | Local bundle adjustment was too slow to keep up with 30 fps |
| `Reg/Force3DoF` | false | Full 6DoF for odometry, because the rover pitches and rolls. Forcing 3DoF lost tracking more often in testing |

## 4. SLAM / map graph (`rtabmap`)

| Parameter | Value | Why |
|---|---|---|
| `Reg/Force3DoF` | rover: true, handheld: false | Rover: an x/y/yaw-only graph, so roll/pitch drift can't tilt the clouds. Handheld must be false, or the clouds are drawn level when the camera was tilted. `mapping.sh` sets this from `HANDHELD` |
| `subscribe_odom_info` | true | Uses odometry quality info |
| `Rtabmap/DetectionRate` | 2.0 | 2 map updates per second, about 50 ms each |
| `RGBD/LinearUpdate` / `RGBD/AngularUpdate` | 0.1 / 0.1 | Adds a new map node every 0.1 m or 0.1 rad |
| `Mem/STMSize`, `Mem/NotLinkedNodesKept` | 10, false | Memory size and cleanup |
| `Vis/MaxDepth` | 5.0 | Depth limit for map registration |

**Loop closure**

| Parameter | Value | Why |
|---|---|---|
| `Kp/MaxFeatures` | 500 | More visual words per node, so revisited places are recognized more reliably |
| `Vis/MinInliers` | 15 | Accepts a loop closure with 15 matches instead of 20; `RGBD/OptimizeMaxError` still rejects bad ones |
| `RGBD/ProximityMaxGraphDepth` | **0** (no limit) | The default only looks 50 nodes (about 5 m) back, so returning after a long loop was never checked |
| `RGBD/ProximityAngle` | 60 | Allows more heading difference when returning to a place |
| `RGBD/OptimizeMaxError` | 3.0 | Rejects closures that bend the graph too much, which guards against false matches on repetitive regolith |
| `Optimizer/Iterations` | 100 | Graph optimization iterations |
| `RGBD/LocalBundleOnLoopClosure` | true | A more accurate snap when a loop closes |
| `RGBD/NeighborLinkRefining` | true | Re-registers consecutive nodes so drift doesn't smear surfaces |

**AprilTag landmarks**

| Parameter | Value | Why |
|---|---|---|
| `landmark_linear_variance` | 0.0025 (about 5 cm) | Trusts tag position |
| `landmark_angular_variance` | 9999 | Ignores tag orientation, which is noisy at 640×360 and can flip and twist the map |

**Saved map (`LOCALIZE=true`)**

| Parameter | Value | Why |
|---|---|---|
| `Mem/IncrementalMemory` / `Mem/InitWMWithAllNodes` | false / true | Localizes on a saved map without changing it |

## 5. Occupancy grid for Nav2 (`rtabmap`: `/map`, `/cloud_map`)

| Parameter | Value | Why |
|---|---|---|
| `Grid/Sensor` | 1 | Grid built from the depth image |
| `Grid/RangeMin` / `Grid/RangeMax` | 0.2 / 4.0 m | Range limits, done on the laptop instead of the OAK's filters |
| `Grid/DepthDecimation` | 4 | Fewer points, faster |
| `Grid/CellSize` | 0.05 | 5 cm cells |
| `Grid/MaxObstacleHeight` | 1.0 | Ignores points above 1 m |
| `Grid/RayTracing` | true | Clears free space |
| `Grid/MaxGroundAngle` | **25** | Slopes steeper than 25° (rocks, crater rims) count as obstacles. The default 45° marked rock sides as drivable |
| `Grid/MinClusterSize` | 20 | Drops small specks of stereo noise |
| `Grid/NoiseFilteringRadius` / `Grid/NoiseFilteringMinNeighbors` | 0.1 / 5 | Removes isolated noise points |

## 6. Foxglove display cloud (`map_assembler`: `/viz/cloud_map`)

Display only: it doesn't affect `/map` or Nav2. It's a denser cloud, close to `rtabmap_viz`'s 3D view.

| Parameter | Value |
|---|---|
| `regenerate_local_grids` | true |
| `Grid/3D` | true |
| `Grid/CellSize` | 0.03 |
| `Grid/RangeMin` / `Grid/RangeMax` | 0.2 / 3.5 m |
| `Grid/MaxObstacleHeight` | 0 (no height cut) |
| `Grid/RayTracing` | false |
| `Grid/DepthDecimation` | 4 |
| `Grid/NoiseFilteringRadius` / `Grid/NoiseFilteringMinNeighbors` | 0.1 / 5 |
