"""Turn a :class:`Scenario` into simulated LSM6DSOX data using gnss-ins-sim.

Pipeline (the "why" of each step is in the comments below):

1. Scenario -> attitude / linear-acceleration profiles on the ODR grid.
2. Profiles -> gnss-ins-sim motion-definition file (type-1 rate commands).
3. gnss-ins-sim runs the strapdown kinematics and adds white noise, bias and
   bias drift at an *oversampled* rate.
4. Block-average down to the ODR, apply per-unit gyro scale error, convert
   frames/units, quantize to the sensor's LSB, and save.
"""
from __future__ import annotations

import json
import tempfile
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List

import numpy as np

from . import frames
from .scenario import Scenario
from .sensor import draw_static_errors, gnss_ins_sim_error_dict, quantize

# Column order of the CSV; the viewer and README rely on it.
CSV_COLUMNS: List[str] = [
    "t_s",
    "ax_g", "ay_g", "az_g",              # simulated accelerometer (specific force), g
    "gx_dps", "gy_dps", "gz_dps",        # simulated gyroscope, deg/s
    "roll_deg", "pitch_deg", "yaw_deg",  # truth attitude (same convention as sensor axes)
    "ref_ax_g", "ref_ay_g", "ref_az_g",  # noise-free accelerometer
    "ref_gx_dps", "ref_gy_dps", "ref_gz_dps",  # noise-free gyroscope
    "disturbance_active",                # 1 while an external accel disturbance (gust) is open
]


@dataclass
class ImuDataset:
    t_s: np.ndarray            # (n,)
    accel_g: np.ndarray        # (n,3) measured
    gyro_dps: np.ndarray       # (n,3) measured
    att_deg: np.ndarray        # (n,3) truth roll, pitch, yaw
    ref_accel_g: np.ndarray    # (n,3) noise-free
    ref_gyro_dps: np.ndarray   # (n,3) noise-free
    disturbance_active: np.ndarray  # (n,) 0/1: external accel disturbance (gust) open
    meta: Dict

    def table(self) -> np.ndarray:
        return np.column_stack([self.t_s, self.accel_g, self.gyro_dps, self.att_deg,
                                self.ref_accel_g, self.ref_gyro_dps,
                                self.disturbance_active.astype(float)])

    def save(self, out_dir: str | Path) -> Path:
        """Write imu.csv + meta.json (+ motion_def.csv); returns the CSV path."""
        out = Path(out_dir)
        out.mkdir(parents=True, exist_ok=True)
        csv_path = out / "imu.csv"
        # Last column is a boolean 0/1; keep integer-looking formatting.
        fmt = ["%.6f"] + ["%.9g"] * (len(CSV_COLUMNS) - 2) + ["%.0f"]
        np.savetxt(csv_path, self.table(), delimiter=",", header=",".join(CSV_COLUMNS),
                   comments="", fmt=fmt)
        meta = dict(self.meta)
        motion = meta.pop("_motion_def_text", None)
        if motion is not None:
            (out / "motion_def.csv").write_text(motion, encoding="utf-8")
        (out / "meta.json").write_text(json.dumps(meta, indent=2), encoding="utf-8")
        return csv_path


def load_csv(csv_path: str | Path) -> ImuDataset:
    """Load a CSV written by :meth:`ImuDataset.save` (used by the viewer)."""
    csv_path = Path(csv_path)
    data = np.genfromtxt(csv_path, delimiter=",", names=True)
    cols = lambda *names: np.column_stack([data[n] for n in names])  # noqa: E731
    meta_path = csv_path.with_name("meta.json")
    meta = json.loads(meta_path.read_text(encoding="utf-8")) if meta_path.exists() else {}
    n = data["t_s"].shape[0]
    # Older CSVs (pre disturbance flag) still load; treat as never-active.
    if "disturbance_active" in data.dtype.names:
        dist = np.asarray(data["disturbance_active"], dtype=float)
    else:
        dist = np.zeros(n, dtype=float)
    return ImuDataset(
        t_s=data["t_s"],
        accel_g=cols("ax_g", "ay_g", "az_g"),
        gyro_dps=cols("gx_dps", "gy_dps", "gz_dps"),
        att_deg=cols("roll_deg", "pitch_deg", "yaw_deg"),
        ref_accel_g=cols("ref_ax_g", "ref_ay_g", "ref_az_g"),
        ref_gyro_dps=cols("ref_gx_dps", "ref_gy_dps", "ref_gz_dps"),
        disturbance_active=dist,
        meta=meta,
    )


def _motion_def_text(sc: Scenario, att_frd_deg: np.ndarray, acc_frd: np.ndarray) -> str:
    """Build the gnss-ins-sim motion-definition CSV (type-1 = rate commands).

    Rate commands (instead of absolute targets) give full control over timing:
    absolute-target types run through gnss-ins-sim's PD controller and may not
    finish inside the segment, which would distort the profile we asked for.
    """
    s = sc.sensor
    fs = s.odr_hz
    osr = s.sim_oversample
    n = acc_frd.shape[0]
    # Euler rates in deg/s, columns ordered as the file expects: yaw, pitch, roll.
    rates = np.diff(att_frd_deg, axis=0) * fs          # (n,3) as roll, pitch, yaw
    # Segment duration: slightly under osr sim steps. gnss-ins-sim does
    # ceil(duration*fs) for sizing but round() for stepping, so an exact value
    # can flip to osr+1 through floating-point error.
    seg_s = (osr - 0.25) / s.sim_fs_hz

    r0, p0, y0 = att_frd_deg[0]
    lines = [
        "ini lat (deg),ini lon (deg),ini alt (m),ini vx_body (m/s),ini vy_body (m/s),"
        "ini vz_body (m/s),ini yaw (deg),ini pitch (deg),ini roll (deg)",
        # float() because numpy 2 reprs scalars as "np.float64(...)", which genfromtxt can't parse.
        f"{float(sc.lat_deg)!r},{float(sc.lon_deg)!r},{float(sc.alt_m)!r},0,0,0,"
        f"{float(y0)!r},{float(p0)!r},{float(r0)!r}",
        "command type,yaw (deg/s),pitch (deg/s),roll (deg/s),vx_dot (m/s2),vy_dot (m/s2),"
        "vz_dot (m/s2),max time (s),gps visibility",
    ]
    for k in range(n):
        roll_r, pitch_r, yaw_r = rates[k]
        ax, ay, az = acc_frd[k]
        lines.append(f"1,{yaw_r:.9g},{pitch_r:.9g},{roll_r:.9g},{ax:.9g},{ay:.9g},{az:.9g},{seg_s:.12g},0")
    return "\n".join(lines) + "\n"


def generate(sc: Scenario) -> ImuDataset:
    """Run the full pipeline for one scenario."""
    # Imported lazily so `--help` and the viewer work without gnss-ins-sim installed.
    from gnss_ins_sim.sim import imu_model, ins_sim

    s = sc.sensor
    osr = s.sim_oversample
    frame = sc.body_frame

    # 1. profiles in the user-facing convention -> gnss-ins-sim's FRD/NED convention
    _, att_out_deg, acc_out, disturbance = sc.build_profiles()
    n = acc_out.shape[0]
    att_frd_deg = np.column_stack(frames.euler_to_frd(att_out_deg[:, 0], att_out_deg[:, 1],
                                                      att_out_deg[:, 2], frame))
    acc_frd = frames.output_to_frd_vec(acc_out, frame)

    # 2. motion definition
    motion_text = _motion_def_text(sc, att_frd_deg, acc_frd)

    # 3. per-unit static errors, drawn in the output frame, injected in FRD
    rng = np.random.default_rng(sc.seed)
    static = draw_static_errors(s, rng)
    err = gnss_ins_sim_error_dict(
        s,
        accel_offset_mps2_frd=frames.output_to_frd_vec(static["accel_offset_g"] * frames.GRAVITY_STD, frame),
        gyro_offset_dps_frd=frames.output_to_frd_vec(static["gyro_offset_dps"], frame),
    )
    imu = imu_model.IMU(accuracy=err, axis=6, gps=False)

    # gnss-ins-sim uses numpy's *global* RNG for noise/bias drift; seed it for repeatability.
    np.random.seed(sc.seed)
    with tempfile.TemporaryDirectory() as tmp:
        md_path = Path(tmp) / "motion_def.csv"
        md_path.write_text(motion_text, encoding="utf-8")
        sim = ins_sim.Sim([s.sim_fs_hz, 0, 0], str(md_path), ref_frame=0, imu=imu,
                          mode=None, env=sc.vibration.env_for_gnss_ins_sim(), algorithm=None)
        sim.run(1)
    dm = sim.dmgr

    accel_raw = dm.accel.data[0]                 # (n*osr,3) m/s^2, FRD, with errors
    gyro_raw = dm.gyro.data[0]                   # rad/s
    ref_accel = dm.ref_accel.data
    ref_gyro = dm.ref_gyro.data
    att_ref = dm.ref_att_euler.data              # rad, columns yaw, pitch, roll (aerospace)
    t_sim = np.asarray(dm.time.data)

    n_sim = n * osr
    if accel_raw.shape[0] < n_sim:
        raise RuntimeError(f"gnss-ins-sim returned {accel_raw.shape[0]} samples, expected {n_sim}")

    def block_mean(x: np.ndarray) -> np.ndarray:
        # Averaging osr samples both decimates and acts as the sensor's digital
        # low-pass; that is what makes the density-based noise numbers land
        # correctly at the ODR (sigma_out = ND*sqrt(ODR/2)).
        return x[:n_sim].reshape(n, osr, 3).mean(axis=1)

    g = frames.GRAVITY_STD
    to_g = lambda a: frames.frd_to_output_vec(block_mean(a), frame) / g  # noqa: E731
    to_dps = lambda w: np.rad2deg(frames.frd_to_output_vec(block_mean(w), frame))  # noqa: E731

    accel_g = to_g(accel_raw)
    gyro_dps = to_dps(gyro_raw) * static["gyro_scale"]
    ref_accel_g = to_g(ref_accel)
    ref_gyro_dps = to_dps(ref_gyro)

    # Truth attitude is block-averaged the same way as the sensor data (after
    # unwrapping so yaw crossing +/-180 does not average to nonsense).  That keeps
    # the truth centred on the same instant as the averaged accel/gyro samples;
    # sampling it at the block end instead would add half a block (~5 ms) of
    # skew, which shows up as spurious tilt error during fast motion.
    att_mean = block_mean(np.unwrap(att_ref, axis=0))
    roll, pitch, yaw = frames.euler_from_frd(np.rad2deg(att_mean[:, 2]),
                                             np.rad2deg(att_mean[:, 1]),
                                             np.rad2deg(att_mean[:, 0]), frame)
    att_deg = np.column_stack([roll, pitch, (yaw + 180.0) % 360.0 - 180.0])
    # Timestamp = end of the averaging block, when a real sensor would present the result.
    t_s = t_sim[np.arange(1, n + 1) * osr - 1]

    if s.quantize:
        accel_g = quantize(accel_g, s.accel_lsb_g, s.accel_fs_g)
        gyro_dps = quantize(gyro_dps, s.gyro_lsb_dps, s.gyro_fs_dps)

    meta = {
        "scenario": sc.name,
        "body_frame": frame,
        "navigation_frame": "NWU" if frame == "flu" else "NED",
        "units": {
            "t": "s", "accel": "g", "gyro": "deg/s", "attitude": "deg",
            "disturbance_active": "0/1 boolean",
        },
        "columns": CSV_COLUMNS,
        "sample_rate_hz": s.odr_hz,
        "samples": int(n),
        "seed": sc.seed,
        "location": {"lat_deg": sc.lat_deg, "lon_deg": sc.lon_deg, "alt_m": sc.alt_m},
        "static_errors_output_frame": {k: np.asarray(v).tolist() for k, v in static.items()},
        "scenario_definition": sc.to_dict(),
        "_motion_def_text": motion_text,
    }
    # Boolean profile is already on the ODR grid; cast to float 0/1 for CSV / PWL.
    dist_f = np.asarray(disturbance, dtype=float)
    return ImuDataset(t_s, accel_g, gyro_dps, att_deg, ref_accel_g, ref_gyro_dps, dist_f, meta)
