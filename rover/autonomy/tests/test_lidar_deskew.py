"""Unit tests for rover/autonomy/scripts/lidar_deskew (no ROS needed).

    pip install numpy scipy pytest
    python -m pytest rover/autonomy/tests/test_lidar_deskew.py -q
"""
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts" / "lidar_deskew"))
import deskew_core as dc  # noqa: E402
import make_sim_bag as sim  # noqa: E402


def imu_for(pose, t0, t1, rate=200.0):
    t = np.arange(t0 - 0.05, t1 + 0.05, 1.0 / rate)
    return t, sim.body_rate(pose, t)


def rms(a, b):
    return float(np.sqrt(np.mean(np.sum((a - b) ** 2, axis=1))))


def test_still_scan_is_unchanged():
    _, pose, _ = sim.profile("still")
    p, t, _, gt = sim.simulate_scan(pose, 10, np.random.default_rng(0), 0.0)
    ti, wi = imu_for(pose, t.min(), t.max())
    out, t_ref, _ = dc.deskew_scan(p, t, ti, wi)
    assert t_ref == pytest.approx(t.max())
    assert np.abs(out - p).max() < 1e-9


def test_fast_twist_matches_ground_truth():
    _, pose, _ = sim.profile("twist")
    p, t, _, gt = sim.simulate_scan(pose, 40, np.random.default_rng(0), 0.0)   # ~2.4 rad/s yaw
    ti, wi = imu_for(pose, t.min(), t.max())
    out, _, _ = dc.deskew_scan(p, t, ti, wi)
    assert rms(p, gt) > 0.3                 # raw scan is badly skewed (tens of cm)
    assert rms(out, gt) < 0.003             # deskewed to within a few mm


@pytest.mark.parametrize("scan", [50, 70, 90])
def test_rover_drive_needs_odometry(scan):
    _, pose, _ = sim.profile("drive")
    p, t, _, gt = sim.simulate_scan(pose, scan, np.random.default_rng(0), 0.0)
    ti, wi = imu_for(pose, t.min(), t.max())
    mid = 0.5 * (t.min() + t.max())
    h = 1e-3
    Rb, _ = pose.base(np.array([mid]))
    v_b = Rb[0].inv().apply((pose.base(np.array([mid + h]))[1][0] - pose.base(np.array([mid - h]))[1][0]) / (2 * h))
    b = -sim.LIDAR_IN_BASE                  # base_link origin in the lidar frame (no mounting rotation)
    rot_only, _, _ = dc.deskew_scan(p, t, ti, wi)
    full, _, _ = dc.deskew_scan(p, t, ti, wi, v_lin=v_b, b=b)
    assert rms(full, gt) < 0.01
    assert rms(full, gt) < 0.3 * rms(rot_only, gt)


def test_reference_time_start_and_middle():
    _, pose, _ = sim.profile("twist")
    p, t, _, _ = sim.simulate_scan(pose, 40, np.random.default_rng(0), 0.0)
    ti, wi = imu_for(pose, t.min(), t.max())
    for t_ref in (t.min(), 0.5 * (t.min() + t.max())):
        out, _, _ = dc.deskew_scan(p, t, ti, wi, t_ref=t_ref)
        R_r, x_r = pose(np.array([t_ref]))
        R_p, x_p = pose(t)
        expect = R_r[0].inv().apply(R_p.apply(p) + x_p - x_r[0])
        assert rms(out, expect) < 0.003


def test_nan_points_stay_nan_and_imu_gaps_hold_rate():
    _, pose, _ = sim.profile("twist")
    p, t, _, gt = sim.simulate_scan(pose, 40, np.random.default_rng(0), 0.0)
    p[:5] = np.nan
    ti, wi = imu_for(pose, t.min(), t.max(), rate=50.0)   # sparse IMU still works
    out, _, _ = dc.deskew_scan(p, t, ti, wi)
    assert np.isnan(out[:5]).all()
    assert rms(out[5:], gt[5:]) < 0.02


H = 1_760_000_000.0  # realistic lidar clock (s)


@pytest.mark.parametrize("raw,header,expect_mode", [
    (H + np.array([0.0, 0.05, 0.1]), H + 0.1, "absolute"),           # rslidar_sdk XYZIRT: absolute s
    ((H + np.array([0.0, 0.05, 0.1])) * 1e9, H + 0.1, "absolute"),   # absolute ns
    (np.array([0.0, 0.05, 0.1]), H, "relative"),                     # relative s
    (np.array([0.0, 5e7, 1e8]), H, "relative"),                      # relative ns
    (np.array([0.0, 5e4, 9.99e4]), H, "relative"),                   # relative us
    (np.array([0.0, 50.0, 99.9]), H, "relative"),                    # relative ms
])
def test_time_formats(raw, header, expect_mode):
    t, mode = dc.to_absolute_seconds(raw, header)
    assert mode == expect_mode
    assert t.max() - t.min() == pytest.approx(0.1, abs=2e-4)
    assert abs(t.min() - H) < 0.2


def test_gyro_bias_estimator_only_updates_when_still():
    est = dc.GyroBiasEstimator(window_s=1.0)
    rng = np.random.default_rng(0)
    bias = np.array([0.01, -0.02, 0.005])
    for k in range(400):  # 2 s moving: no estimate
        est.add(k / 200, bias + np.array([0, 0, 1.0 * np.sin(k / 20)]), 1.0 + 0.1 * np.sin(k / 7))
    assert not est.has_bias
    for k in range(400, 800):  # 2 s still
        est.add(k / 200, bias + rng.normal(0, 0.003, 3), 1.0 + rng.normal(0, 0.002))
    assert est.has_bias
    assert np.allclose(est.bias, bias, atol=0.002)


def test_axes_check_and_fast_lio_extrinsic():
    q = dc.axes_to_quat("-z", "+y")                       # the simulator's mounting
    assert np.allclose(Rotation.from_quat(q).as_matrix(), sim.R_LIDAR_FROM_IMU.as_matrix(), atol=1e-9)
    assert np.allclose(dc.axes_to_quat("+z", "+x"), [0, 0, 0, 1])
    R_fl, T_fl = dc.fast_lio_extrinsic(q, (0.0, 0.0, 1.0))
    assert np.allclose(R_fl, sim.R_LIDAR_FROM_IMU.inv().as_matrix())   # FAST-LIO wants lidar -> IMU
    assert np.allclose(T_fl, [0.0, 0.0, 1.0])
    with pytest.raises(ValueError):
        dc.axes_to_quat("+z", "-z")


def test_pointcloud2_round_trip_keeps_every_byte():
    dt = sim.XYZIRT
    rec = np.zeros(7, dt)
    rec["x"], rec["ring"], rec["timestamp"] = np.arange(7), 3, 1e9 + np.arange(7) * 1e-3
    data = bytearray(rec.tobytes())
    data[24:26] = b"\xab\xcd"                             # bytes no field describes must survive
    fields = [SimpleNamespace(name=n, offset=o, datatype=d, count=1) for n, o, d in sim.XYZIRT_FIELDS]
    msg = SimpleNamespace(fields=fields, is_bigendian=False, point_step=26, width=7, height=1, row_step=7 * 26,
                          data=bytes(data))
    arr = dc.cloud_to_struct(msg)
    assert arr.tobytes() == bytes(data)
    assert dc.struct_time_field(arr) == "timestamp"
    arr["x"] += 1.0
    assert dc.struct_xyz(arr)[:, 0].tolist() == list(np.arange(7) + 1.0)


def test_imu_buffer_drops_duplicates_and_old_samples():
    buf = dc.ImuBuffer(seconds=1.0)
    for k in range(300):
        buf.add(k / 100, np.array([k, 0, 0]))
    buf.add(2.99, np.zeros(3))                           # duplicate stamp (doubled publisher)
    buf.add(1.0, np.zeros(3))                            # out of order
    assert 100 <= len(buf.t) <= 101 and buf.latest == pytest.approx(2.99)
    t, w = buf.window(2.5, 2.6, pad=0.0)
    assert t.min() >= 2.5 and t.max() <= 2.6 and len(w) == len(t)
    t, w = buf.window(10.0, 10.1)                         # nothing inside: keep the nearest sample
    assert len(t) == 1


def test_solve_rotation_and_observability():
    rng = np.random.default_rng(1)
    R_true = Rotation.from_euler("xyz", [10, -35, 120], degrees=True)
    b = rng.normal(size=(50, 3))
    R, obs = dc.solve_rotation(R_true.apply(b) + rng.normal(0, 0.01, b.shape), b)
    assert np.degrees((R.inv() * R_true).magnitude()) < 1.0 and obs > 0.5
    b1 = np.outer(rng.normal(size=50), [0.0, 0.0, 1.0])          # every pair along one axis: unobservable
    _, obs1 = dc.solve_rotation(R_true.apply(b1), b1)
    assert obs1 < 0.01


def test_nearest_axis_rotation():
    exact = sim.R_LIDAR_FROM_IMU
    snapped, deg = dc.nearest_axis_rotation(Rotation.from_euler("z", 2, degrees=True) * exact)
    assert deg == pytest.approx(2.0, abs=1e-6)
    assert np.allclose(snapped.as_matrix(), exact.as_matrix())


# ---------------------------------------------------------------------------------------------------------------
# lidar_deskew_node with rclpy stubbed out (runs anywhere; on the rover the real node is the same code)
# ---------------------------------------------------------------------------------------------------------------
import importlib  # noqa: E402
import types  # noqa: E402
from types import SimpleNamespace as NS  # noqa: E402


def load_node(monkeypatch, module="lidar_deskew_node", cls="LidarDeskewNode", out_topic="/rslidar_points_deskewed",
              **params):
    pubs, logs = {}, []
    published = pubs.setdefault(out_topic, [])

    class Logger:
        def info(self, m, **k): logs.append(("INFO", m))
        def warn(self, m, **k): logs.append(("WARN", m))
        def error(self, m, **k): logs.append(("ERROR", m))

    class Node:
        def __init__(self, name): self._l = Logger()
        def declare_parameter(self, name, default): return NS(value=params.get(name, default))
        def create_publisher(self, typ, topic, qos): return NS(publish=pubs.setdefault(topic, []).append)
        def create_subscription(self, *a, **k): return None
        def create_timer(self, *a, **k): return None
        def get_logger(self): return self._l
        def get_clock(self): return NS(now=lambda: Time(seconds=1))

    class Time:
        def __init__(self, seconds=0, nanoseconds=0): self.ns = int(seconds) * 10**9 + int(nanoseconds)
        def to_msg(self): return NS(sec=self.ns // 10**9, nanosec=self.ns % 10**9)

    class PointCloud2:
        def __init__(self): self.header = NS(stamp=None, frame_id="")

    def mod(name, **attrs):
        m = types.ModuleType(name)
        m.__dict__.update(attrs)
        monkeypatch.setitem(sys.modules, name, m)

    enum = NS(BEST_EFFORT=0, RELIABLE=1, KEEP_LAST=0)
    mod("rclpy", init=lambda: None, ok=lambda: True, shutdown=lambda: None, spin=lambda n: None)
    mod("rclpy.node", Node=Node)
    mod("rclpy.qos", QoSProfile=lambda **k: None, ReliabilityPolicy=enum, HistoryPolicy=enum)
    mod("rclpy.duration", Duration=lambda **k: None)
    mod("rclpy.time", Time=Time)
    mod("sensor_msgs")
    mod("sensor_msgs.msg", Imu=object, PointCloud2=PointCloud2, PointField=lambda **k: NS(**k))
    mod("nav_msgs")
    mod("nav_msgs.msg", Odometry=object)
    mod("diagnostic_msgs")
    mod("diagnostic_msgs.msg", DiagnosticArray=lambda: NS(header=NS(stamp=None), status=[]),
        DiagnosticStatus=lambda **k: NS(**k), KeyValue=lambda **k: NS(**k))
    monkeypatch.setitem(sys.modules, "tf2_ros", None)
    monkeypatch.delitem(sys.modules, module, raising=False)
    node = getattr(importlib.import_module(module), cls)()
    node.imu_wait = -1.0  # process as soon as a scan arrives (no wall-clock waiting in tests)
    node.test_pubs = pubs
    return node, published, logs


def stamp(t):
    return NS(sec=int(np.floor(t)), nanosec=int(round((t - np.floor(t)) * 1e9)) % 10**9)


def imu_msg(t, w, acc=(0.0, 0.0, -1.0)):
    return NS(header=NS(stamp=stamp(t)), angular_velocity=NS(x=w[0], y=w[1], z=w[2]),
              linear_acceleration=NS(x=acc[0], y=acc[1], z=acc[2]))


def cloud_msg(p, t_abs, header_t):
    rec = np.zeros(len(p), sim.XYZIRT)
    rec["x"], rec["y"], rec["z"] = p.T
    rec["timestamp"] = t_abs
    fields = [NS(name=n, offset=o, datatype=d, count=1) for n, o, d in sim.XYZIRT_FIELDS]
    return NS(header=NS(stamp=stamp(header_t), frame_id="rslidar"), height=1, width=len(p), fields=fields,
              is_bigendian=False, point_step=26, row_step=26 * len(p), data=rec.tobytes(), is_dense=True)


def decode(out):
    return np.frombuffer(bytes(out.data), dtype=sim.XYZIRT)


T_ABS = 1_760_000_000.0
Q_SIM = [0.707107, 0.707107, 0.0, 0.0]


def feed_twist_scan(node, scan=40, imu_shift=0.0):
    _, pose, _ = sim.profile("twist")
    p, t, _, gt = sim.simulate_scan(pose, scan, np.random.default_rng(0), 0.0)
    ti = np.arange(t.min() - 1.5, t.max() + 0.02, 0.005)
    w_imu = sim.R_LIDAR_FROM_IMU.inv().apply(sim.body_rate(pose, ti))
    acc = sim.R_LIDAR_FROM_IMU.inv().apply([0.0, 0.0, 1.0])
    for tk, wk in zip(ti, w_imu):
        node.on_imu(imu_msg(T_ABS + tk + imu_shift, wk, acc))
    node.on_cloud(cloud_msg(p, T_ABS + t, T_ABS + t.min()))   # header = FIRST point, like ts_first_point: true
    return p, t, gt


def test_node_deskews_and_stamps_scan_end(monkeypatch):
    node, pub, logs = load_node(monkeypatch, imu_to_cloud_quat_xyzw=Q_SIM, odom_topic="")
    p, t, gt = feed_twist_scan(node)
    assert len(pub) == 1
    out = decode(pub[0])
    xyz = np.stack([out["x"], out["y"], out["z"]], axis=1).astype(float)
    assert rms(xyz, gt) < 0.005 < rms(p, gt)
    st = pub[0].header.stamp
    assert st.sec + st.nanosec * 1e-9 == pytest.approx(T_ABS + t.max(), abs=1e-6)   # re-stamped at scan end
    assert np.array_equal(out["timestamp"], T_ABS + t)                                # other fields untouched
    assert not [m for lvl, m in logs if lvl == "ERROR"]


def test_node_passes_scan_through_when_clocks_differ(monkeypatch):
    node, pub, logs = load_node(monkeypatch, imu_to_cloud_quat_xyzw=Q_SIM, odom_topic="")
    p, _, _ = feed_twist_scan(node, imu_shift=-100.0)       # IMU on a different clock
    out = decode(pub[0])
    assert np.allclose(np.stack([out["x"], out["y"], out["z"]], axis=1), p, atol=1e-5)
    assert any("Clocks differ" in m for lvl, m in logs if lvl == "ERROR")


def test_node_rejects_bad_point_times(monkeypatch):
    node, pub, logs = load_node(monkeypatch, imu_to_cloud_quat_xyzw=Q_SIM, odom_topic="")
    p = np.ones((10, 3))
    node.on_cloud(cloud_msg(p, T_ABS + np.linspace(0, 5, 10), T_ABS))   # 5 s "scan"
    assert len(pub) == 1 and any("span" in m for lvl, m in logs if lvl == "ERROR")


def test_node_odometry_interpolation_and_glitch_rejection(monkeypatch):
    node, pub, logs = load_node(monkeypatch, imu_to_cloud_quat_xyzw=Q_SIM, odom_topic="/odom")

    def odom(t, vx):
        return NS(header=NS(stamp=stamp(T_ABS + t)), child_frame_id="base_link",
                  twist=NS(twist=NS(linear=NS(x=vx, y=0.0, z=0.0))),
                  pose=NS(pose=NS(position=NS(x=0.0, y=0.0, z=0.0), orientation=NS(x=0.0, y=0.0, z=0.0, w=1.0))))
    node.on_odom(odom(0.0, 1.0))
    node.on_odom(odom(0.1, 2.0))
    node.on_odom(odom(0.2, 99.0))                            # glitch: ignored
    v, frame = node.odom_velocity(T_ABS + 0.05)
    assert v[0] == pytest.approx(1.5) and frame == "base_link"
    assert node.odom_velocity(T_ABS + 5.0) is None            # stale
    assert any("Ignoring odometry" in m for lvl, m in logs if lvl == "WARN")


def odom_msg(t, v=(0.0, 0.0, 0.0), w=(0.0, 0.0, 0.0), pos=(0.0, 0.0, 0.0), yaw=0.0, frame="base_link"):
    q = Rotation.from_euler("z", yaw).as_quat()
    return NS(header=NS(stamp=stamp(T_ABS + t)), child_frame_id=frame,
              twist=NS(twist=NS(linear=NS(x=v[0], y=v[1], z=v[2]), angular=NS(x=w[0], y=w[1], z=w[2]))),
              pose=NS(pose=NS(position=NS(x=pos[0], y=pos[1], z=pos[2]),
                              orientation=NS(x=q[0], y=q[1], z=q[2], w=q[3]))))


def test_gyro_bias_estimator_ignores_steady_turn_when_told_moving():
    turn = np.array([0.0, 0.0, 0.1])                     # slow steady arc: the gyro alone looks still
    est = dc.GyroBiasEstimator(window_s=1.0)
    for k in range(400):
        est.add(k / 200, turn, 1.0)
    assert est.has_bias and np.allclose(est.bias, turn)  # why odometry gating is needed
    est = dc.GyroBiasEstimator(window_s=1.0)
    for k in range(400):
        est.add(k / 200, turn, 1.0, moving=True)
    assert not est.has_bias


def test_node_does_not_learn_bias_while_odometry_says_moving(monkeypatch):
    node, _, _ = load_node(monkeypatch, imu_to_cloud_quat_xyzw=Q_SIM, odom_topic="/odom")
    for k in range(400):                                 # 2 s steady arc at 0.5 m/s, 0.1 rad/s
        t = k / 200
        if k % 10 == 0:
            node.on_odom(odom_msg(t, v=(0.5, 0.0, 0.0), w=(0.0, 0.0, 0.1)))
        node.on_imu(imu_msg(T_ABS + t, (0.0, 0.0, 0.1)))
    assert not node.bias.has_bias
    for k in range(400, 800):                            # then stopped for 2 s: bias is learned
        t = k / 200
        if k % 10 == 0:
            node.on_odom(odom_msg(t))
        node.on_imu(imu_msg(T_ABS + t, (0.01, -0.02, 0.005)))
    assert node.bias.has_bias and np.allclose(node.bias.bias, [0.01, -0.02, 0.005])


def test_node_trusts_zero_twist_from_a_source_that_publishes_twist(monkeypatch):
    node, _, _ = load_node(monkeypatch, imu_to_cloud_quat_xyzw=Q_SIM, odom_topic="/odom")
    node.on_odom(odom_msg(0.0, v=(1.0, 0.0, 0.0)))
    node.on_odom(odom_msg(0.1, pos=(0.0, 0.0, 0.0)))     # stopped
    node.on_odom(odom_msg(0.2, pos=(0.3, 0.0, 0.0)))     # EKF pose correction while stopped: not a velocity
    v, _ = node.odom_velocity(T_ABS + 0.2)
    assert np.allclose(v, 0.0)


def test_node_differentiates_pose_at_interval_middle(monkeypatch):
    node, _, _ = load_node(monkeypatch, imu_to_cloud_quat_xyzw=Q_SIM, odom_topic="/Odometry")
    # FAST-LIO style: twist always empty. Driving 2 m/s along world +y while facing +y (yaw 90 deg).
    for k in range(4):
        node.on_odom(odom_msg(0.1 * k, pos=(0.0, 0.2 * k, 0.0), yaw=np.pi / 2, frame="body"))
    ts = [o[0] - T_ABS for o in node.odom]
    assert ts[1:] == pytest.approx([0.05, 0.15, 0.25])   # mean velocity of each interval, at its middle
    v, frame = node.odom_velocity(T_ABS + 0.15)
    assert np.allclose(v, [2.0, 0.0, 0.0]) and frame == "body"   # forward in the body frame
    assert node.rover_moving(T_ABS + 0.3)


def test_clock_offset_takes_the_smallest_recent_delay():
    c = dc.ClockOffset(window_s=5.0)
    assert c.offset is None
    for k in range(100):                                  # backlog (seen on the real Airy): 20 s of old IMU stamps
        c.add(stamp=5.0 + 0.2 * k, received=1000.0 + 0.001 * k)   # delivered within 0.1 s
    for k in range(200):                                  # live at 50 Hz, delay 2-12 ms, true offset 975 s
        c.add(stamp=25.0 + 0.02 * k, received=1000.0 + 0.02 * k + 0.002 + 0.01 * ((k * 7) % 11) / 10)
    assert c.offset == pytest.approx(975.002, abs=1e-6)


T_LIDAR = 13961.0           # the Airy's own clock with use_lidar_clock: true (seconds since power-up)


def test_node_maps_odometry_from_ros_time_onto_the_lidar_clock(monkeypatch):
    node, pub, logs = load_node(monkeypatch, imu_to_cloud_quat_xyzw=Q_SIM, odom_topic="/odom")
    ros_offset = T_ABS - T_LIDAR
    clock = {"now": 0.0}
    node._ros_now = lambda: clock["now"]
    for k in range(100):                                  # IMU on the lidar clock, received 3 ms later in ROS time
        t = T_LIDAR + 0.02 * k
        clock["now"] = t + ros_offset + 0.003
        node.on_imu(imu_msg(t, (0.0, 0.0, 0.0)))
    for k in range(5):                                    # odometry stamped in ROS time
        node.on_odom(odom_msg(T_LIDAR - T_ABS + 1.6 + 0.1 * k + ros_offset, v=(1.0, 0.0, 0.0)))
    v, _ = node.odom_velocity(T_LIDAR + 1.8)              # queried on the lidar clock, like process() does
    assert v[0] == pytest.approx(1.0)
    assert node.odom[-1][0] == pytest.approx(T_LIDAR + 2.0 - 0.003, abs=1e-6)
    assert any("another clock" in m for lvl, m in logs if lvl == "INFO")
    _, _, values = node.health()
    assert values["odometry_clock"].startswith("mapped")


def test_node_ignores_odometry_on_another_clock_until_offset_known(monkeypatch):
    node, _, logs = load_node(monkeypatch, imu_to_cloud_quat_xyzw=Q_SIM, odom_topic="/odom")
    node._ros_now = lambda: None                          # no ROS clock: offset can't be measured
    node.on_imu(imu_msg(T_LIDAR, (0.0, 0.0, 0.0)))
    node.on_odom(odom_msg(5.0, v=(1.0, 0.0, 0.0)))        # stamp = T_ABS + 5 s, far from the lidar clock
    assert not node.odom
    assert any("offset" in m for lvl, m in logs if lvl == "WARN")


def test_node_warns_about_placeholder_quaternion(monkeypatch):
    _, _, logs = load_node(monkeypatch)
    assert any("placeholder" in m for lvl, m in logs if lvl == "WARN")


def test_node_fast_lio_odometry_uses_imu_frame(monkeypatch):
    node, _, _ = load_node(monkeypatch, imu_to_cloud_quat_xyzw=Q_SIM, odom_topic="/Odometry",
                           rotation_center_in_cloud_xyz=[0.0, 0.0, 1.0])
    R, b = node.base_extrinsic("rslidar", "body")            # FAST-LIO child frame: not in TF, it IS the IMU
    assert np.allclose(R.as_quat(), node.R_ci.as_quat()) and np.allclose(b, [0.0, 0.0, 1.0])


def test_node_diagnostics_and_preview(monkeypatch):
    node, pub, _ = load_node(monkeypatch, imu_to_cloud_quat_xyzw=Q_SIM, odom_topic="", preview_stride=10)
    level, summary, _ = node.health()
    assert level == 2 and "No scans" in summary                # nothing deskewed yet -> ERROR
    p, _, _ = feed_twist_scan(node)
    assert len(pub) == 1
    raw = decode(node.test_pubs["~/preview_raw"][0])
    desk = decode(node.test_pubs["~/preview_deskewed"][0])
    assert len(raw) == len(desk) == len(p[::10])
    assert np.allclose(raw["x"], p[::10, 0], atol=1e-5) and not np.allclose(desk["x"], raw["x"], atol=1e-3)
    node.publish_diagnostics()
    st = node.test_pubs["/diagnostics"][0].status[0]
    vals = {kv.key: kv.value for kv in st.values}
    assert vals["passed_through"] == "0" and float(vals["scans_per_s"]) > 0
    assert st.level == bytes([1]) and "bias" in st.message      # twisting the whole time: bias not estimated yet


def test_velodyne_struct_for_fast_lio():
    rec = np.zeros(6, sim.XYZIRT)
    rec["x"], rec["intensity"], rec["ring"] = np.arange(6), 200, np.arange(6)
    rec["x"][2] = np.nan
    t = T_ABS + np.array([0.03, 0.0, 0.01, 0.09, 0.05, 0.02])      # not time-ordered
    out, t0 = dc.to_velodyne_struct(rec, t)
    assert t0 == T_ABS and len(out) == 5                           # NaN point dropped
    assert out["time"][-1] == out["time"].max() > 0                # FAST-LIO checks the LAST point's time
    assert np.allclose(np.sort(out["time"]), [0.0, 0.02, 0.03, 0.05, 0.09], atol=1e-6)
    assert out.dtype["time"] == np.float32 and out.dtype["intensity"] == np.float32 and out["intensity"][0] == 200


def test_rslidar_to_fastlio_node(monkeypatch):
    node, pub, _ = load_node(monkeypatch, module="rslidar_to_fastlio", cls="RslidarToFastLio",
                             out_topic="/rslidar_points_fastlio")
    _, pose, _ = sim.profile("twist")
    p, t, _, _ = sim.simulate_scan(pose, 40, np.random.default_rng(0), 0.0)
    node.on_cloud(cloud_msg(p, T_ABS + t, T_ABS + t.max()))         # header at the LAST point (ts_first_point false)
    out = pub[0]
    st = out.header.stamp
    assert st.sec + st.nanosec * 1e-9 == pytest.approx(T_ABS + t.min(), abs=1e-6)   # FAST-LIO: stamp = scan start
    # read it back the way PCL does in FAST-LIO: by field name/offset
    rec = dc.cloud_to_struct(out)
    assert set(rec.dtype.names) == {"x", "y", "z", "intensity", "time", "ring"} and out.point_step == 24
    assert np.allclose(np.sort(rec["time"]), np.sort(t - t.min()), atol=1e-6)
    assert rec["time"][-1] == rec["time"].max()
