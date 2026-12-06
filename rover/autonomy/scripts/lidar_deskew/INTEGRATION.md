# Bringing lidar deskewing up on the rover

This is a checklist for the Jetson. Every step has a pass check, so you know whether it worked before moving
on. Background is in `README.md`.

## 0. Prerequisites

| Check | Pass if |
|---|---|
| rslidar_sdk built with `ENABLE_IMU_DATA_PARSE=ON`, `POINT_TYPE XYZIRT` | `ros2 topic echo /rslidar_points --field fields --once` lists `timestamp` |
| `use_lidar_clock: true` in the rslidar config | The node logs no "Clocks differ" error (step 4) |
| `sudo apt install python3-scipy python3-numpy ros-humble-tf2-ros-py`; `pip install rosbags` (offline tools only) | `python3 -c "import scipy, rosbags"` |
| `colcon build --packages-select rover && source install/setup.bash` | `ros2 pkg executables rover \| grep lidar_deskew` |

## 1. Record a calibration run (2 minutes)

Lidar and IMU running, in a room with walls (not an open field):

```bash
ros2 bag record -o calib /rslidar_points /rslidar_imu_data
```

Hold still for 3 s. Then tip forward/back for about 4 s, side to side for about 4 s, and twist left/right for
about 4 s, each at roughly 1 rad/s (a brisk wrist motion). Hold still for 3 s at the end.

## 2. Calibrate (IMU→lidar rotation + IMU time offset)

```bash
ros2 run rover airy_deskew_eval.py inspect calib                   # every line [OK]; [WARN] about g is expected
ros2 run rover airy_deskew_eval.py calibrate calib --sensor-origin <rslidar.yaml x y z>
```

| Output | Pass if |
|---|---|
| `observability` | ≥ 0.05. Below that, it prints [FAIL] and no quaternion: redo the run with more tipping |
| `residual RMS` | < 1 deg per 0.1 s |
| "Using the axis-aligned mounting" | The Airy's IMU is axis-aligned, so the estimate should snap |
| Optional: also run the manual axis check and pass `--imu-to-lidar-quat` | `[OK] Axis check quaternion is <3 deg from this calibration` |

Paste `imu_to_cloud_quat_xyzw` (and `imu_time_offset` if it says so) into `config/lidar_deskew.yaml`. The
FAST-LIO2 lines it prints (`extrinsic_T`, `extrinsic_R`, `time_offset_lidar_to_imu`) go into Allan's
`rover/autonomy/config/airy.yaml`. Pass `--sensor-origin 0 0 1` while `rslidar.yaml` has `z: 1.0`.

> The calibration only applies to the cloud **as published**. If someone changes the rslidar_sdk transform
> (`roll/pitch/yaw` in `rslidar.yaml`) or remounts the lidar, redo steps 1–2.

## 3. Lever arm for translation (only when the rover drives)

The node needs `base_link → rslidar` in TF, where `rslidar` means the *published cloud frame*, after any driver
transform. If nothing else publishes it, measure it and add it at launch:

```bash
ros2 launch rover lidar_deskew.py publish_lidar_tf:=true lidar_x:=<m> lidar_y:=<m> lidar_z:=<m> \
    lidar_roll:=<rad> lidar_pitch:=<rad> lidar_yaw:=<rad>
```

Check with `ros2 run tf2_ros tf2_echo base_link rslidar`.

## 4. Run it

```bash
ros2 launch rover lidar_deskew.py                       # velocity from /odom/ekf
ros2 launch rover lidar_deskew.py odom_topic:=/Odometry # velocity from FAST-LIO2
```

Keep the rover still for 1 s after starting. Expected log lines:

```
[lidar_deskew] /rslidar_points + /rslidar_imu_data + /odom/ekf -> /rslidar_points_deskewed; imu_to_cloud_quat=[...]
[lidar_deskew] Gyro bias estimated (still for 1.0 s): [...] rad/s
[lidar_deskew] Base extrinsic rslidar <- base_link: base origin at [...] m in rslidar
[lidar_deskew] 100 scans deskewed in the last 10 s, 12.3 ms each, ..., odometry used on 100, passed through unchanged 0
```

| Symptom | Cause / fix |
|---|---|
| "imu_to_cloud_quat_xyzw is the identity placeholder" | Step 2 not done |
| "IMU does not cover this scan ... Clocks differ" | `use_lidar_clock: true`, or set `imu_time_offset` |
| "Point times span X s" | rslidar_sdk not built with XYZIRT, or the time field isn't per-point |
| "No TF rslidar <- base_link" | Step 3 |
| "Odometry ... missing or older than" | `/odom/ekf` not running; check `ros2 topic hz /odom/ekf` |
| "Odometry ... is on another clock than the lidar" (INFO) | Expected with `use_lidar_clock: true`: the Airy stamps with its own clock (seconds since power-up), odometry with ROS time. The node measures the offset and maps odometry onto the lidar clock; `/diagnostics` shows `odometry_clock: mapped ...` |
| "... offset between the clocks is not known yet" | No ROS clock in the node (shouldn't happen on the rover); odometry is ignored, rotation-only deskew |
| `passed through unchanged` > 0 | The Jetson can't keep up (see the ms per scan) or the IMU is lagging |
| "No TF rslidar <- body" | Shouldn't happen: `imu_body_frames` must contain `body` for FAST-LIO's `/Odometry` |
| Deskewed cloud looks *worse* than raw | Wrong quaternion: redo step 2 |

## 5. Wire up the consumers

* **Patchwork++ / octomap / grid_map / elevation mapping:** subscribe to `/rslidar_points_deskewed` (same
  frame, same fields). For Patchwork++: `cloud_topic:=rslidar_points_deskewed`.
* **FAST-LIO2 / RKO-LIO:** keep the **raw** cloud. They deskew internally.
* **Allan's FAST-LIO2** (`mapping.launch.py` + `rover/autonomy/config/airy.yaml`, merged into `lidar_jetson_test` in PR #42): start the field
  adapter, and point FAST-LIO at it:

  ```bash
  ros2 launch rover lidar_deskew.py fastlio_adapter:=true odom_topic:=/Odometry
  ros2 launch rover mapping.launch.py config_path:=<ws>/src/rsx-rover/rover/autonomy/config       config_file:=airy.yaml rviz:=false
  ```

  In `airy.yaml`: `lid_topic: "/rslidar_points_fastlio"`, `lidar_type: 2`, `timestamp_unit: 0`. Without the
  adapter, FAST-LIO reads all-zero point times and guesses them from yaw, likely backwards for our flipped Airy
  (see README). `rover/autonomy/config/` isn't installed by CMake, hence the source-tree `config_path`.

  | Check | Pass if |
  |---|---|
  | `ros2 topic hz /rslidar_points_fastlio` | ~10 Hz |
  | `ros2 topic echo /rslidar_points_fastlio --field fields --once` | `x y z intensity time ring` |
  | FAST-LIO log | no "Failed to find match for field 'time'" warning |
  | Twist the rover in place | `/cloud_registered` walls stay single; `/path` doesn't jump |
* **Rover launch:** to start it with the rest of the rover, add this to `rover_jetson.py` after the rslidar_sdk
  node:

```python
IncludeLaunchDescription(
    PythonLaunchDescriptionSource(
        os.path.join(get_package_share_directory('rover'), 'launch', 'lidar_deskew.py')),
    launch_arguments={'odom_topic': '/odom/ekf'}.items()),
```

(CMake installs `rover/autonomy/launch/` into `share/rover/launch/`, alongside the top-level `launch/` files.)

## 6. Watch it in Foxglove

```bash
sudo apt install ros-humble-foxglove-bridge          # once, on the Jetson
ros2 launch rover lidar_deskew.py foxglove:=true fastlio_adapter:=true odom_topic:=/Odometry
```

On the base-station laptop, open Foxglove and connect with "Open connection" → Foxglove WebSocket →
`ws://<jetson-ip>:8765`. Then use Layouts → Import from file → `config/foxglove/lidar_deskew.json`.

| Panel | Pass if |
|---|---|
| Deskew check (red raw, green deskewed) | Twisting the rover: red walls double/bend, green stay single |
| lidar_deskew health | Green (OK). Yellow at start-up until the rover has been still for 1 s |
| FAST-LIO2 | Map builds; `/path` follows the rover |
| Gyro plot | Moves when the rover turns (confirms the IMU stream) |

The deskew panel shows every 20th point at 2 Hz over the radio. Full clouds are listed but hidden. Tick them
on a wired link or when you open a bag in Foxglove.

## 7. Verify on the real Airy

Record the *Testing* slide runs with the deskewed topic included:

```bash
ros2 bag record -o T2_twist /rslidar_points /rslidar_imu_data /rslidar_points_deskewed /odom/ekf
ros2 run rover airy_deskew_eval.py evaluate T2_twist --imu-to-lidar-quat <q> \
    --deskewed-topic /rslidar_points_deskewed --out results/T2_twist
```

Pass: the still row doesn't change, at least 50% of the skew is removed in the fastest bin, and walls are
single, straight lines in `fastest_scan_topdown.png`. For T4 (driving), add
`--odom-topic /odom/ekf --base-in-cloud <base_link origin in rslidar>`.
