# Lidar deskewing (RoboSense Airy)

The Airy sweeps for about 100 ms per scan, so if the rover moves during a scan, walls bend or double. This
folder moves every point into the pose the sensor had at the end of its scan (motion compensation). Rotation
comes from the Airy's built-in IMU, and translation from the rover's odometry.

| File | What it is |
|---|---|
| `lidar_deskew_node.py` | ROS 2 node for the rover: `/rslidar_points` + `/rslidar_imu_data` (+ odometry) → `/rslidar_points_deskewed` |
| `deskew_core.py` | The math (no ROS). The node, the evaluator and the unit tests all run this same code |
| `airy_deskew_eval.py` | Offline tool on rosbags: `inspect` (sanity checks), `calibrate` (IMU→lidar rotation + IMU time offset from a recording), `axes` (the same rotation from the manual axis check), `evaluate` (scores the deskew) |
| `INTEGRATION.md` | **Rover bring-up checklist**: calibrate, lever arm, launch, expected logs, troubleshooting, wiring consumers |
| `rslidar_to_fastlio.py` | Republishes the **raw** cloud as `/rslidar_points_fastlio` in the field layout mainline FAST-LIO2 reads (`lidar_type: 2`) |
| `imu_g_to_si.py` | Republishes the IMU in m/s² on `/rslidar_imu_si` (only RKO-LIO needs this) |
| `make_sim_bag.py` | Builds a fake Airy bag (room + spinning lidar + IMU + odometry) to test everything without hardware |
| `../../tests/test_lidar_deskew.py` | Unit tests (`python -m pytest rover/autonomy/tests/test_lidar_deskew.py`) |
| `config/lidar_deskew.yaml` | Node parameters (repo-level `config/`) |
| `config/foxglove/lidar_deskew.json` | Foxglove layout: raw vs deskewed overlay, FAST-LIO2 map/path, gyro plot, node health |
| `config/airy_rko_lio.yaml` | RKO-LIO config (alternative deskew/odometry used for cross-checking) |
| `rover/autonomy/launch/lidar_deskew.py` | Launch file |

## How it works

For a point measured at time `t`, the node outputs `p_end = R_endᵀ (R(t) p + x(t) − x_end)`:

* **Rotation `R(t)`**: the node integrates the gyro over the scan after rotating it into the cloud frame and
  removing the gyro bias. The bias is re-estimated every time the rover stands still for 1 s.
* **Translation `x(t)`**: the node integrates the velocity of the cloud frame's origin, `v_base − ω × b`, where
  `v_base` is the odometry child frame's velocity (`/odom/ekf`, `/zed_node/odom`, or FAST-LIO's `/Odometry`) and
  `b` is the base origin in the cloud frame (looked up in TF). If odometry is missing or stale, the node falls
  back to rotation only.
* The output keeps every input field (ring, intensity, timestamp) and the input frame. It is stamped at the
  scan end, the same convention as RKO-LIO and FAST-LIO.

Measured on simulated bags (`make_sim_bag.py`; the score is the 90th-percentile fit error to a still map, so
lower is better):

| Run (simulated) | Motion | Raw | This node | Skew removed | Perfect deskew |
|---|---|---|---|---|---|
| Twist (T2) | yaw up to 2.4 rad/s | 23.6 cm | 3.3 cm | 99% | — |
| Rock (T3) | pitch/roll up to 1.3 rad/s | 6.3 cm | 3.5 cm | 86% | 3.5 cm |
| Rover drive, with odometry | up to 1.6 m/s + steering + bumps | 9.6 cm | 5.0 cm | 68% | 5.0 cm |
| Rover drive, rotation only | same | 9.6 cm | 6.5 cm | 46% (fails) | 5.0 cm |
| Rover drive, `ts_first_point: true` | same | 8.9 cm | 4.0 cm | 79% | — |
| Still (T0) | none | 2.8 cm | 2.8 cm | no change | — |

"Perfect deskew" is the simulator's ground truth. When it scores the same as the node, everything the
evaluator can measure has been removed; on the rover runs, the remaining error comes from the rover having
driven away from where the reference map was built. Rotation-only deskew is **not enough on a driving rover**,
so set `odom_topic`.

## Setup (once)

1. rslidar_sdk: `ENABLE_IMU_DATA_PARSE ON`, `POINT_TYPE XYZIRT`, `use_lidar_clock: true`. With the lidar clock,
   clouds and IMU are stamped with the Airy's own clock (seconds since power-up, seen on real recordings), not ROS
   time; the node maps odometry onto it automatically (`odom_clock_tolerance`). The Airy IMU publishes 50 Hz.
   (see *Lidar Slides → IMU Setup*).
2. `colcon build --packages-select rover && source install/setup.bash`
3. **IMU→lidar rotation (required).** The Airy driver does not publish the rotation from its IMU to the lidar,
   and a wrong rotation makes the cloud *worse* than not deskewing. The easiest way is from a 20 s recording:
   `ros2 run rover airy_deskew_eval.py calibrate <bag>`, which also finds the IMU time offset (see
   `INTEGRATION.md`). The manual axis check below is the cross-check. Do this check on the cloud exactly as
   rslidar_sdk publishes it, with the same driver transform you drive with:
   1. Find the cloud's +x side: in a Foxglove top view, hold a box next to the lidar, and see which side it
      appears on at positive x.
   2. With the rover level and still, run `ros2 topic echo /rslidar_imu_data --field linear_acceleration`. The
      axis reading about +1 is "up" (write −z if z reads −1).
   3. Tip the rover so the +x side goes down. The axis that drops toward −0.7 is "x-down".
   4. Run
      `ros2 run rover airy_deskew_eval.py axes --up=<axis> --x-down=<axis> --sensor-origin <rslidar.yaml x y z>`
      and paste the `imu_to_cloud_quat_xyzw` line into `config/lidar_deskew.yaml`. The same command prints the
      RKO-LIO and FAST-LIO2 extrinsics.
4. Only if `odom_topic` is set: TF must contain `<odom child frame>` → `rslidar` (normally `base_link` →
   `rslidar`). If nothing else publishes it, use
   `ros2 launch rover lidar_deskew.py publish_lidar_tf:=true lidar_x:=.. lidar_z:=.. lidar_roll:=..`
   with measured values.

## Run

```bash
ros2 launch rover lidar_deskew.py                          # velocity from /odom/ekf
ros2 launch rover lidar_deskew.py odom_topic:=/Odometry    # velocity from FAST-LIO2
ros2 launch rover lidar_deskew.py odom_topic:=''           # rotation only (hand-held / turntable)
```

Keep the rover still for the first second so the gyro bias is estimated. The node logs every 10 s: scans
processed, milliseconds per scan, peak rotation rate, how many scans used odometry, and how many were passed
through unchanged. Downstream nodes (Patchwork++, octomap, grid_map) should subscribe to
`/rslidar_points_deskewed`.

## Working with SLAM (Allan's FAST-LIO2: `rover/autonomy/config/airy.yaml`, `mapping.launch.py`)

Allan's setup was merged into `lidar_jetson_test` (PR #42), and that branch merges with this one without conflicts. Three things
need to line up:

* **Fields.** `airy.yaml` uses `lidar_type: 2` (Velodyne). That handler reads float `intensity`, a float32 `time`
  relative to the header stamp, and uint16 `ring`. rslidar_sdk publishes uint8 `intensity` and an absolute
  float64 `timestamp`, so PCL zeroes both. FAST-LIO then guesses point times from the yaw angle, assuming a
  Velodyne-style clockwise spin. The driver's `pitch: π` flip reverses the spin direction in the published frame,
  so if the Airy spins like a Velodyne, FAST-LIO's own deskew runs backwards and adds skew. Fix: run `rslidar_to_fastlio.py` (`fastlio_adapter:=true`) and set
  `lid_topic: /rslidar_points_fastlio`. It only renames and converts fields. The points stay raw, because
  FAST-LIO deskews them itself; never feed it `/rslidar_points_deskewed`.
* **Extrinsic.** FAST-LIO's `extrinsic_R/T` is the LiDAR pose in the IMU frame (the inverse of our quaternion),
  and it must describe the cloud *as published*, after the driver's `pitch: π`, `z: 1.0` transform.
  `airy_deskew_eval.py calibrate ... --sensor-origin 0 0 1` prints the exact `extrinsic_T`, `extrinsic_R` and
  `time_offset_lidar_to_imu` lines. The values currently in `airy.yaml` don't include the flip or the 1 m
  offset, so check them against `calibrate`.
* **Velocity.** With `odom_topic:=/Odometry` the node uses FAST-LIO's pose (its twist is empty, so the pose is
  differentiated). FAST-LIO's child frame `body` is the Airy IMU and isn't in the rover TF tree. The node knows
  this (`imu_body_frames: [body]`), so no TF is needed.

## Foxglove

```bash
sudo apt install ros-humble-foxglove-bridge
ros2 launch rover lidar_deskew.py foxglove:=true fastlio_adapter:=true
```

In Foxglove, open a connection to `ws://<jetson-ip>:8765`. Then use Layouts → Import from file →
`config/foxglove/lidar_deskew.json`. The layout has four panels:

* **Deskew check**: top-down view in the `rslidar` frame, with the raw scan in red and the deskewed scan in
  green. Walls that are doubled in red should be single in green.
* **FAST-LIO2**: `/cloud_registered`, `/path` and `/Odometry`.
* **Gyro plot**: the Airy gyro. Skew grows with the rotation rate.
* **Health**: the node's `/diagnostics`, with scans/s, ms per scan, scans passed through, gyro bias and
  odometry use.

Over the rover radio the deskew panel uses the `/lidar_deskew/preview_*` topics: every 20th point at 2 Hz,
about 0.9 MB/s (`preview_stride`, `preview_rate`). Full scans are about 4.5 MB each at 10 Hz, so they are hidden in the layout. Tick
`/rslidar_points` and `/rslidar_points_deskewed` in the panel settings on a wired link, or when you open a
recorded bag. Foxglove opens ROS 2 `.db3`/`.mcap` bags directly, including the simulated ones from
`make_sim_bag.py`.

## Testing on the real Airy (Lidar Slides → Testing)

```bash
ros2 bag record -o T2_twist /rslidar_points /rslidar_imu_data /rslidar_packets /odom/ekf /rslidar_points_deskewed
python3 airy_deskew_eval.py inspect T2_twist
python3 airy_deskew_eval.py evaluate T2_twist --imu-to-lidar-quat QX QY QZ QW --deskewed-topic /rslidar_points_deskewed --out results/T2_twist
# rover driving: add  --odom-topic /odom/ekf --base-in-cloud BX BY BZ
```

Pass criteria are on the *Testing (3)* slide: no change when still (within 0.2 cm), at least 50% of the skew
removed at the fastest motion, and walls single and straight in `fastest_scan_topdown.png`. If the evaluator
warns that the quaternion makes +z point away from up, redo the axis check.

Without hardware: `python make_sim_bag.py sim_twist --profile twist` (also `rock`, `slow`, `still`, `drive`),
then `evaluate` it. The sim's IMU is mounted as `axes --up=-z --x-down=+y`.
