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
