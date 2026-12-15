"""Quick sanity checks: ``python -m imu_sim selftest``.

Catches the mistakes that are easy to make and hard to spot in plots: flipped
axis signs between frames, a wrong noise-density conversion, or gravity
pointing the wrong way.
"""
from __future__ import annotations

import numpy as np

from . import frames
from .generator import generate
from .scenario import Perturbation, Scenario
from .sensor import SensorConfig

_results = []


def _check(name: str, ok: bool, detail: str = "") -> None:
    _results.append(ok)
    print(f"[{'PASS' if ok else 'FAIL'}] {name}" + (f"  ({detail})" if detail else ""))


def _noiseless_sensor(**kw) -> SensorConfig:
    """Sensor with every error source off, so geometry can be checked exactly."""
    base = dict(quantize=False, gyro_noise_mdps_rt_hz=0.0, accel_noise_ug_rt_hz=1e-9,
                accel_offset_mg=0.0, gyro_offset_dps=0.0, gyro_scale_error_pct=0.0,
                gyro_bias_instab_dph=0.0, accel_bias_instab_mg=0.0)
    base.update(kw)
    return SensorConfig(**base)


def _check_tilt_formulas() -> None:
    rng = np.random.default_rng(0)
    r, p = np.deg2rad(rng.uniform(-60, 60, 50)), np.deg2rad(rng.uniform(-60, 60, 50))
    y = np.deg2rad(rng.uniform(-180, 180, 50))
    R = frames.euler_to_dcm(r, p, y)
    # Specific force of a stationary sensor is -gravity expressed in body axes.
    up_flu = np.einsum("nji,j->ni", R, np.array([0, 0, 1.0]))      # NWU: gravity is -z, so f = +z
    up_frd = np.einsum("nji,j->ni", R, np.array([0, 0, -1.0]))     # NED: gravity is +z, so f = -z
    for frame, f in (("flu", up_flu), ("frd", up_frd)):
        rr, pp = frames.tilt_from_accel(f, frame)
        err = max(np.abs(rr - r).max(), np.abs(pp - p).max())
        _check(f"tilt_from_accel round-trip ({frame})", err < 1e-9, f"max err {err:.1e} rad")


def _check_frame_equivalence() -> None:
    """FLU and FRD runs of the same physical motion must differ only by axis flips."""
    pert = [Perturbation("tilt_pulse", "roll", 1, 2, 10), Perturbation("tilt_pulse", "pitch", 4, 2, 8),
            Perturbation("accel_pulse", "x", 7, 1, 1.0)]
    out = {}
    for frame in ("flu", "frd"):
        # FRD pitch/yaw have the opposite sign of FLU; flip the *inputs* so the motion is identical.
        sgn = 1.0 if frame == "flu" else -1.0
        ps = [Perturbation(p.kind, p.axis, p.start_s, p.duration_s,
                           p.amplitude * (sgn if p.axis == "pitch" else 1.0), p.freq_hz) for p in pert]
        sc = Scenario(name=frame, duration_s=10, body_frame=frame, sensor=_noiseless_sensor(), perturbations=ps)
        out[frame] = generate(sc)
    flip = np.array([1, -1, -1])
    a_err = np.abs(out["flu"].accel_g - out["frd"].accel_g * flip).max()
    g_err = np.abs(out["flu"].gyro_dps - out["frd"].gyro_dps * flip).max()
    _check("FLU vs FRD accel equivalence", a_err < 1e-6, f"max diff {a_err:.1e} g")
    _check("FLU vs FRD gyro equivalence", g_err < 1e-6, f"max diff {g_err:.1e} dps")


def _check_hover_geometry() -> None:
    sc = Scenario(name="geo", duration_s=12, body_frame="flu", sensor=_noiseless_sensor(),
                  initial_attitude_deg=[3.0, -2.0, 0.0],
                  perturbations=[Perturbation("tilt_pulse", "roll", 2, 4, 12),
                                 Perturbation("tilt_sine", "pitch", 6, 4, 6, freq_hz=1.0)])
    ds = generate(sc)
    _check("level gravity ~ +1 g on Z (FLU)", abs(np.hypot(*ds.ref_accel_g[:5, :].mean(0)[1:]) - 1.0) < 0.01,
           f"|f|={np.linalg.norm(ds.ref_accel_g[:5].mean(0)):.4f} g")
    roll, pitch = frames.tilt_from_accel(ds.ref_accel_g, "flu")
    err = max(np.abs(np.rad2deg(roll) - ds.att_deg[:, 0]).max(), np.abs(np.rad2deg(pitch) - ds.att_deg[:, 1]).max())
    _check("accel tilt matches truth attitude", err < 0.1, f"max err {err:.3f} deg")
    peak = ds.att_deg[:, 0].max()
    _check("roll pulse reaches requested amplitude", abs(peak - (3.0 + 12.0)) < 0.5, f"peak {peak:.2f} deg")
    # Small-angle sanity: integrated roll rate should follow truth roll to within a fraction of a degree.
    dt = np.diff(ds.t_s).mean()
    roll_int = ds.att_deg[0, 0] + np.cumsum(ds.ref_gyro_dps[:, 0]) * dt
    gerr = np.abs(roll_int - ds.att_deg[:, 0]).max()
    _check("gyro-x integrates to roll (small angle)", gerr < 1.0, f"max err {gerr:.2f} deg")


def _check_disturbance_flag() -> None:
    """Flag is high only for external accel events, not commanded tilt or jitter."""
    sc = Scenario(
        name="dist", duration_s=20, sensor=_noiseless_sensor(),
        perturbations=[
            Perturbation("tilt_noise", "roll", 0, 20, 0.3, freq_hz=2.0),
            Perturbation("tilt_pulse", "roll", 5, 2, 8),  # coordinated maneuver -> flag stays 0
            # return_to_rest doubles the accel window: active for 2 s starting at t=12.
            Perturbation("accel_pulse", "y", 12, 1.0, 2.0, return_to_rest=True),
        ],
    )
    ds = generate(sc)
    t = ds.t_s
    flag = ds.disturbance_active > 0.5
    during_tilt = flag[(t >= 5.0) & (t <= 7.0)]
    _check("disturbance_active ignores commanded tilt",
           during_tilt.size > 0 and not during_tilt.any(),
           f"active fraction during tilt={during_tilt.mean() if during_tilt.size else 'n/a'}")
    # Mid-run quiet stretch (after tilt, before gust) must stay low despite tilt_noise.
    quiet = flag[(t > 8.0) & (t < 11.5)]
    _check("disturbance_active ignores tilt_noise", quiet.size > 0 and not quiet.any(),
           f"active fraction in quiet={quiet.mean() if quiet.size else 'n/a'}")
    during_gust = flag[(t >= 12.0) & (t <= 14.0)]
    _check("disturbance_active spans accel return_to_rest",
           during_gust.size > 0 and during_gust.all(),
           f"active fraction={during_gust.mean() if during_gust.size else 'n/a'}")


def _check_noise_levels() -> None:
    cfg = SensorConfig(quantize=False, accel_offset_mg=0.0, gyro_offset_dps=0.0, gyro_scale_error_pct=0.0,
                       gyro_bias_instab_dph=0.0, accel_bias_instab_mg=0.0)
    ds = generate(Scenario(name="noise", duration_s=300, sensor=cfg, seed=11))
    exp_gyro = cfg.gyro_nd_dps * np.sqrt(cfg.odr_hz / 2.0)
    exp_acc = cfg.accel_nd_mps2 / 9.80665 * np.sqrt(cfg.odr_hz / 2.0)
    got_gyro = ds.gyro_dps.std(axis=0).mean()
    got_acc = ds.accel_g.std(axis=0).mean()
    _check("gyro noise = density * sqrt(ODR/2)", abs(got_gyro / exp_gyro - 1) < 0.08,
           f"{got_gyro * 1e3:.1f} vs {exp_gyro * 1e3:.1f} mdps")
    _check("accel noise = density * sqrt(ODR/2)", abs(got_acc / exp_acc - 1) < 0.08,
           f"{got_acc * 1e3:.3f} vs {exp_acc * 1e3:.3f} mg")


def run() -> int:
    _results.clear()
    _check_tilt_formulas()
    _check_frame_equivalence()
    _check_hover_geometry()
    _check_disturbance_flag()
    _check_noise_levels()
    ok = all(_results)
    print("\nAll checks passed." if ok else "\nSome checks FAILED.")
    return 0 if ok else 1
