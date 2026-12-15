"""Scenario description: a hover plus a list of perturbations.

A scenario is plain JSON (see ``scenarios/``).  Perturbations are summed on top
of a perfect hover and turned into two time series on the ODR grid:

* ``att_deg``   (n+1, 3): roll, pitch, yaw in the scenario's body-frame convention
* ``acc_mps2``  (n,   3): extra body-frame linear acceleration (x, y, z)

The generator then differentiates those into the rate commands gnss-ins-sim
expects.
"""
from __future__ import annotations

import json
from dataclasses import dataclass, field, fields
from pathlib import Path
from typing import Any, Dict, List, Optional

import numpy as np
from scipy.signal import butter, sosfilt

from .frames import check_frame
from .sensor import SensorConfig

TILT_AXES = {"roll": 0, "pitch": 1, "yaw": 2}
ACCEL_AXES = {"x": 0, "y": 1, "z": 2}

# kind -> (what it drives, short description) -- also used by the README/CLI help.
PERTURBATION_KINDS = {
    "tilt_pulse": "Smooth bump in roll/pitch/yaw (e.g. a gust torque or stick tap).",
    "tilt_sine": "Windowed sinusoidal roll/pitch/yaw oscillation (e.g. prop-wash wobble).",
    "tilt_noise": "Band-limited random roll/pitch/yaw (e.g. controller jitter in hover).",
    "accel_pulse": "Body-frame linear-acceleration pulse (e.g. a wind gust shoving the drone).",
    "accel_sine": "Windowed sinusoidal linear acceleration (e.g. shaking / bobbing).",
}

# External disturbances only (gust shove / shake). Commanded attitude (tilt_*) is
# coordinated craft motion, not an external disturbance, so it does not raise the flag.
DISTURBANCE_KINDS = frozenset({"accel_pulse", "accel_sine"})


@dataclass
class Perturbation:
    kind: str
    axis: str                      # roll|pitch|yaw for tilt_*, x|y|z for accel_*
    start_s: float = 0.0           # when the window opens
    duration_s: float = 1.0        # window length
    amplitude: float = 1.0         # deg (tilt_pulse/sine), deg RMS (tilt_noise), m/s^2 (accel_*)
    freq_hz: float = 1.0           # sine frequency / noise bandwidth
    ramp_s: float = -1.0           # raised-cosine edge length; <0 = min(0.25 s, duration/2)
    return_to_rest: bool = True    # accel_pulse only: add a mirrored pulse so net velocity change is zero
    seed: Optional[int] = None     # tilt_noise only: override the scenario seed

    def __post_init__(self) -> None:
        if self.kind not in PERTURBATION_KINDS:
            raise ValueError(f"unknown perturbation kind {self.kind!r}; valid: {sorted(PERTURBATION_KINDS)}")
        valid = TILT_AXES if self.kind.startswith("tilt") else ACCEL_AXES
        if self.axis not in valid:
            raise ValueError(f"{self.kind}: axis must be one of {sorted(valid)}, got {self.axis!r}")
        if self.duration_s <= 0:
            raise ValueError(f"{self.kind}: duration_s must be > 0")
        if self.freq_hz <= 0:
            raise ValueError(f"{self.kind}: freq_hz must be > 0")

    @classmethod
    def from_dict(cls, d: Dict[str, Any]) -> "Perturbation":
        known = {f.name for f in fields(cls)}
        unknown = set(d) - known
        if unknown:
            raise ValueError(f"unknown perturbation keys {sorted(unknown)}; valid: {sorted(known)}")
        return cls(**d)


@dataclass
class Vibration:
    """Always-on sensor-level vibration added *after* the motion (e.g. motor noise)."""

    accel_rms_g: List[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
    gyro_rms_dps: List[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
    # Optional single tone (applied to accel and gyro with the amplitudes below).
    tone_hz: float = 0.0
    accel_tone_g: List[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
    gyro_tone_dps: List[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])

    @classmethod
    def from_dict(cls, d: Dict[str, Any]) -> "Vibration":
        known = {f.name for f in fields(cls)}
        unknown = set(d) - known
        if unknown:
            raise ValueError(f"unknown vibration keys {sorted(unknown)}; valid: {sorted(known)}")
        return cls(**d)

    def env_for_gnss_ins_sim(self) -> Optional[Dict[str, str]]:
        """Translate into gnss-ins-sim's ``env`` strings (it supports one vib model per sensor)."""
        def vec(v):
            return "[" + " ".join(repr(float(x)) for x in v) + "]"

        env: Dict[str, str] = {}
        if self.tone_hz > 0 and (any(self.accel_tone_g) or any(self.gyro_tone_dps)):
            # gnss-ins-sim allows only one model per sensor; a tone wins over random noise.
            if any(self.accel_tone_g):
                env["acc"] = f"{vec(self.accel_tone_g)}g-{float(self.tone_hz)!r}hz-sinusoidal"
            if any(self.gyro_tone_dps):
                env["gyro"] = f"{vec(self.gyro_tone_dps)}d-{float(self.tone_hz)!r}hz-sinusoidal"
        if "acc" not in env and any(self.accel_rms_g):
            env["acc"] = f"{vec(self.accel_rms_g)}g-random"
        if "gyro" not in env and any(self.gyro_rms_dps):
            env["gyro"] = f"{vec(self.gyro_rms_dps)}d-random"
        return env or None


@dataclass
class Scenario:
    name: str = "hover"
    duration_s: float = 30.0
    seed: int = 1
    body_frame: str = "flu"
    lat_deg: float = 40.0
    lon_deg: float = -75.0
    alt_m: float = 0.0
    # Initial attitude in the body_frame convention (roll, pitch, yaw), degrees.
    initial_attitude_deg: List[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
    sensor: SensorConfig = field(default_factory=SensorConfig)
    vibration: Vibration = field(default_factory=Vibration)
    perturbations: List[Perturbation] = field(default_factory=list)

    def __post_init__(self) -> None:
        check_frame(self.body_frame)
        if self.duration_s <= 0:
            raise ValueError("duration_s must be > 0")
        if len(self.initial_attitude_deg) != 3:
            raise ValueError("initial_attitude_deg must be [roll, pitch, yaw]")

    # ---- I/O ----------------------------------------------------------------
    @classmethod
    def from_dict(cls, d: Dict[str, Any]) -> "Scenario":
        d = dict(d)
        d.pop("_comment", None)
        loc = d.pop("location", {})
        for src, dst in (("lat_deg", "lat_deg"), ("lon_deg", "lon_deg"), ("alt_m", "alt_m")):
            if src in loc:
                d[dst] = loc[src]
        d["sensor"] = SensorConfig.from_dict(d.get("sensor", {}))
        d["vibration"] = Vibration.from_dict(d.get("vibration", {}))
        d["perturbations"] = [Perturbation.from_dict(p) for p in d.get("perturbations", [])]
        known = {f.name for f in fields(cls)}
        unknown = set(d) - known
        if unknown:
            raise ValueError(f"unknown scenario keys {sorted(unknown)}; valid: {sorted(known)}")
        return cls(**d)

    @classmethod
    def from_json(cls, path: str | Path) -> "Scenario":
        with open(path, "r", encoding="utf-8") as fh:
            return cls.from_dict(json.load(fh))

    def to_dict(self) -> Dict[str, Any]:
        from dataclasses import asdict
        return asdict(self)

    # ---- synthesis ----------------------------------------------------------
    def disturbance_active(self, t: np.ndarray) -> np.ndarray:
        """Boolean mask: True while an *external* disturbance window covers ``t``.

        Only ``accel_pulse`` / ``accel_sine`` (e.g. a wind gust) raise the flag.
        Commanded ``tilt_*`` maneuvers are coordinated craft motion and stay low;
        continuous ``tilt_noise`` and sensor ``vibration`` are background and stay
        low too. For ``accel_pulse`` with ``return_to_rest``, the follow-up cancel
        pulse is included (2x duration) — that whole shove is one disturbance.
        """
        active = np.zeros(np.shape(t), dtype=bool)
        for p in self.perturbations:
            if p.kind not in DISTURBANCE_KINDS:
                continue
            end_s = p.start_s + p.duration_s
            # Mirrored cancel pulse is part of the same shove, so keep the flag high.
            if p.kind == "accel_pulse" and p.return_to_rest:
                end_s = p.start_s + 2.0 * p.duration_s
            active |= (t >= p.start_s) & (t <= end_s)
        return active

    def build_profiles(self):
        """Return (t_edges, att_deg, acc_mps2, disturbance_active) on the ODR grid.

        ``att_deg`` has n+1 rows (attitude at each sample *boundary*) so the
        n rate commands are simple differences; ``acc_mps2`` and
        ``disturbance_active`` have n rows (one value per sample period).
        """
        fs = self.sensor.odr_hz
        n = int(round(self.duration_s * fs))
        if n < 2:
            raise ValueError("scenario too short for the chosen ODR")
        t_edges = np.arange(n + 1) / fs
        t_mid = (np.arange(n) + 0.5) / fs

        att = np.tile(np.asarray(self.initial_attitude_deg, dtype=float), (n + 1, 1))
        acc = np.zeros((n, 3))

        for i, p in enumerate(self.perturbations):
            if p.kind.startswith("tilt"):
                att[:, TILT_AXES[p.axis]] += _tilt_signal(p, t_edges, fs, self.seed + 1000 * (i + 1))
            else:
                acc[:, ACCEL_AXES[p.axis]] += _accel_signal(p, t_mid)
        # Sample the flag at mid-interval so it lines up with the accel/gyro rows.
        return t_edges, att, acc, self.disturbance_active(t_mid)


# ----------------------------------------------------------------------------
# Signal shaping helpers
# ----------------------------------------------------------------------------
def _window(t: np.ndarray, p: Perturbation) -> np.ndarray:
    """Raised-cosine in/out window over [start, start+duration].

    Smooth edges matter: a hard step would demand infinite angular acceleration
    from the (rate-command) path generator and show up as a spike in the gyro.
    """
    ramp = p.ramp_s if p.ramp_s >= 0 else min(0.25, p.duration_s / 2.0)
    ramp = min(ramp, p.duration_s / 2.0)
    u = t - p.start_s
    w = np.zeros_like(t)
    inside = (u >= 0) & (u <= p.duration_s)
    if ramp <= 0:
        w[inside] = 1.0
        return w
    rise = np.clip(u / ramp, 0.0, 1.0)
    fall = np.clip((p.duration_s - u) / ramp, 0.0, 1.0)
    w[inside] = (0.5 * (1 - np.cos(np.pi * rise)) * 0.5 * (1 - np.cos(np.pi * fall)))[inside]
    return w


def _tilt_signal(p: Perturbation, t: np.ndarray, fs: float, default_seed: int) -> np.ndarray:
    w = _window(t, p)
    if p.kind == "tilt_pulse":
        return p.amplitude * w
    if p.kind == "tilt_sine":
        return p.amplitude * np.sin(2 * np.pi * p.freq_hz * (t - p.start_s)) * w
    # tilt_noise: low-pass filtered white noise, scaled to the requested RMS
    rng = np.random.default_rng(p.seed if p.seed is not None else default_seed)
    cutoff = min(p.freq_hz, 0.45 * fs)
    sos = butter(2, cutoff, btype="low", fs=fs, output="sos")
    x = sosfilt(sos, rng.standard_normal(t.size + int(2 * fs)))[int(2 * fs):]  # drop filter warm-up
    x = x / (np.std(x) + 1e-12)
    return p.amplitude * x * w


def _accel_signal(p: Perturbation, t: np.ndarray) -> np.ndarray:
    w = _window(t, p)
    if p.kind == "accel_sine":
        return p.amplitude * np.sin(2 * np.pi * p.freq_hz * (t - p.start_s)) * w
    # accel_pulse
    pulse = p.amplitude * w
    if p.return_to_rest:
        # Subtract an identical pulse right after the first so the net velocity
        # change is zero; otherwise the hover would turn into constant-velocity
        # flight after the gust.
        follow = Perturbation(p.kind, p.axis, p.start_s + p.duration_s, p.duration_s,
                              p.amplitude, p.freq_hz, p.ramp_s, False)
        pulse = pulse - p.amplitude * _window(t, follow)
    return pulse
