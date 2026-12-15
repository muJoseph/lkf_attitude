"""Split ``imu.csv`` into one two-column file per channel for QSPICE PWL sources.

QSPICE's PWL voltage source can load a file that has two columns (time, value),
comma or space separated, and *no header line*.  ``imu.csv`` has a header and many
columns, so it cannot be used directly; this writes ``ax.csv`` ... ``gz.csv``,
``disturbance_active.csv`` (and optionally the truth attitude) instead.

Units are written unchanged (g and deg/s): the source just emits the number as
"volts", and the DLL wrapper should treat it as g / deg/s. The disturbance flag
is 0 or 1 (volts) for external accel disturbances only, so a QSPICE plot can
shade / gate against known gust windows (commanded tilt stays 0).
"""
from __future__ import annotations

from pathlib import Path
from typing import List, Optional

import numpy as np

from .generator import load_csv

TIME_MODES = ("grid", "raw")


def export_pwl(csv_path: str | Path, out_dir: Optional[str | Path] = None,
               time_mode: str = "grid", include_truth: bool = False) -> List[Path]:
    """Write one ``<channel>.csv`` per axis; returns the paths written.

    time_mode:
        ``grid`` (default): sample k is stamped ``k / ODR``, so the first sample is at
            t = 0 and every sample lands exactly on a clock edge of period 1/ODR.  This
            moves the data earlier by 7/8 of a sample period (a constant ~8 ms at 104 Hz),
            which is harmless because the truth columns are shifted identically.
        ``raw``: keep the timestamps from imu.csv (end of each averaging block, i.e.
            ``(k + 7/8) / ODR``) and prepend a t = 0 row repeating the first value so the
            source has a defined value from the start.
    include_truth:
        Also write ``roll.csv``, ``pitch.csv``, ``yaw.csv`` (deg) so the filter output can
        be compared with truth inside QSPICE.
    """
    if time_mode not in TIME_MODES:
        raise ValueError(f"time_mode must be one of {TIME_MODES}")
    csv_path = Path(csv_path)
    if csv_path.is_dir():
        csv_path = csv_path / "imu.csv"
    ds = load_csv(csv_path)
    out = Path(out_dir) if out_dir else csv_path.parent / "pwl"
    out.mkdir(parents=True, exist_ok=True)

    t = np.asarray(ds.t_s, dtype=float)
    if time_mode == "grid":
        fs = ds.meta.get("sample_rate_hz") or 1.0 / np.mean(np.diff(t))
        t = np.arange(len(t)) / float(fs)

    channels = {
        "ax": ds.accel_g[:, 0], "ay": ds.accel_g[:, 1], "az": ds.accel_g[:, 2],
        "gx": ds.gyro_dps[:, 0], "gy": ds.gyro_dps[:, 1], "gz": ds.gyro_dps[:, 2],
        # 0/1 marker for external accel disturbances (gusts); commanded tilt stays 0.
        "disturbance_active": ds.disturbance_active,
    }
    if include_truth:
        channels.update({"roll": ds.att_deg[:, 0], "pitch": ds.att_deg[:, 1], "yaw": ds.att_deg[:, 2]})

    written: List[Path] = []
    for name, v in channels.items():
        tt, vv = t, np.asarray(v, dtype=float)
        if time_mode == "raw" and tt[0] > 0:
            tt, vv = np.concatenate([[0.0], tt]), np.concatenate([[vv[0]], vv])
        path = out / f"{name}.csv"
        # No header, comma-delimited: the format QSPICE's PWL "file" option expects.
        # Boolean channel stays 0/1; others keep full float precision.
        v_fmt = "%.0f" if name == "disturbance_active" else "%.9g"
        np.savetxt(path, np.column_stack([tt, vv]), delimiter=",", fmt=["%.9f", v_fmt])
        written.append(path)
    return written
