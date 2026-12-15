"""LSM6DSOX error model.

Numbers come from the LSM6DSOX datasheet (Table 2, "Mechanical
characteristics", typical values at 1.8 V / 25 C).  Bias *instability* is not
specified by ST, so those values are assumptions typical for consumer MEMS
and are marked as such.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, fields
from typing import Any, Dict

import numpy as np

from .frames import GRAVITY_STD

# Output data rates supported by the part (Hz); both accel and gyro share them.
VALID_ODR_HZ = (12.5, 26, 52, 104, 208, 416, 833, 1666, 3332, 6664)

# Accel noise density in high-performance mode depends on full scale (ug/sqrt(Hz)).
ACCEL_NOISE_UG_RT_HZ = {2: 70.0, 4: 75.0, 8: 80.0, 16: 110.0}
# Sensitivity (LSB size) per full scale.
ACCEL_MG_PER_LSB = {2: 0.061, 4: 0.122, 8: 0.244, 16: 0.488}
GYRO_MDPS_PER_LSB = {125: 4.375, 250: 8.75, 500: 17.5, 1000: 35.0, 2000: 70.0}


@dataclass
class SensorConfig:
    """Simulated LSM6DSOX settings.  Every field can be overridden from a scenario."""

    odr_hz: float = 104.0               # output data rate; also the CSV sample rate
    accel_fs_g: int = 2                 # accel full scale: 2/4/8/16 g
    gyro_fs_dps: int = 250              # gyro full scale: 125/250/500/1000/2000 dps
    sim_oversample: int = 8             # internal sim rate = odr * this; outputs are block-averaged
    quantize: bool = True               # round to LSB and clip to full scale

    gyro_noise_mdps_rt_hz: float = 3.8  # datasheet Rn (high-performance mode)
    accel_noise_ug_rt_hz: float = -1.0  # <=0: pick from datasheet by accel_fs_g

    accel_offset_mg: float = 20.0       # datasheet zero-g level (+/-); sets turn-on bias spread
    gyro_offset_dps: float = 1.0        # datasheet zero-rate level (+/-); sets turn-on bias spread
    gyro_scale_error_pct: float = 1.0   # datasheet sensitivity tolerance (+/-)

    gyro_bias_instab_dph: float = 10.0  # ASSUMED (not in datasheet): bias instability, deg/hr
    accel_bias_instab_mg: float = 0.2   # ASSUMED (not in datasheet): bias instability, mg
    bias_corr_time_s: float = 100.0     # Gauss-Markov correlation time of the instability

    def __post_init__(self) -> None:
        if float(self.odr_hz) not in [float(x) for x in VALID_ODR_HZ]:
            raise ValueError(f"odr_hz must be one of {VALID_ODR_HZ}, got {self.odr_hz}")
        if self.accel_fs_g not in ACCEL_MG_PER_LSB:
            raise ValueError(f"accel_fs_g must be one of {sorted(ACCEL_MG_PER_LSB)}")
        if self.gyro_fs_dps not in GYRO_MDPS_PER_LSB:
            raise ValueError(f"gyro_fs_dps must be one of {sorted(GYRO_MDPS_PER_LSB)}")
        if int(self.sim_oversample) < 1:
            raise ValueError("sim_oversample must be >= 1")
        self.sim_oversample = int(self.sim_oversample)

    @classmethod
    def from_dict(cls, d: Dict[str, Any]) -> "SensorConfig":
        known = {f.name for f in fields(cls)}
        unknown = set(d) - known
        if unknown:
            raise ValueError(f"unknown sensor settings {sorted(unknown)}; valid: {sorted(known)}")
        return cls(**d)

    # ---- derived quantities -------------------------------------------------
    @property
    def sim_fs_hz(self) -> float:
        return self.odr_hz * self.sim_oversample

    @property
    def accel_nd_mps2(self) -> float:
        """Accel noise density, (m/s^2)/sqrt(Hz)."""
        ug = self.accel_noise_ug_rt_hz
        if ug <= 0:
            ug = ACCEL_NOISE_UG_RT_HZ[self.accel_fs_g]
        return ug * 1e-6 * GRAVITY_STD

    @property
    def gyro_nd_dps(self) -> float:
        """Gyro noise density, (deg/s)/sqrt(Hz)."""
        return self.gyro_noise_mdps_rt_hz * 1e-3

    @property
    def accel_lsb_g(self) -> float:
        return ACCEL_MG_PER_LSB[self.accel_fs_g] * 1e-3

    @property
    def gyro_lsb_dps(self) -> float:
        return GYRO_MDPS_PER_LSB[self.gyro_fs_dps] * 1e-3


def draw_static_errors(cfg: SensorConfig, rng: np.random.Generator) -> Dict[str, np.ndarray]:
    """Randomly draw this unit's turn-on offsets and gyro scale errors (per axis).

    The datasheet gives +/- limits, not a distribution, so we treat the limit as
    2 sigma of a normal and clip at the limit.  Values are in the *output* body
    frame.
    """
    def lim_normal(limit: float, n: int = 3) -> np.ndarray:
        return np.clip(rng.normal(0.0, limit / 2.0, n), -limit, limit)

    return {
        "accel_offset_g": lim_normal(cfg.accel_offset_mg * 1e-3),
        "gyro_offset_dps": lim_normal(cfg.gyro_offset_dps),
        "gyro_scale": 1.0 + lim_normal(cfg.gyro_scale_error_pct / 100.0),
    }


def gnss_ins_sim_error_dict(cfg: SensorConfig, accel_offset_mps2_frd: np.ndarray,
                            gyro_offset_dps_frd: np.ndarray) -> Dict[str, np.ndarray]:
    """Build the ``accuracy`` dict for ``gnss_ins_sim.sim.imu_model.IMU``.

    Noise-density conversion: datasheet densities are one-sided PSDs, while
    gnss-ins-sim draws white noise with sigma = N/sqrt(dt) where N is the ARW /
    VRW coefficient.  For a one-sided PSD S, N = sqrt(S/2) -- hence the
    1/sqrt(2).  After block-averaging to the ODR this yields
    sigma_out = ND * sqrt(ODR/2), i.e. the density integrated over ODR/2.
    The factor 60 converts per-sqrt(s) to per-sqrt(hr).
    """
    ones = np.ones(3)
    return {
        "gyro_b": gyro_offset_dps_frd * 3600.0,                          # deg/hr
        "gyro_arw": ones * cfg.gyro_nd_dps / math.sqrt(2.0) * 60.0,       # deg/sqrt(hr)
        "gyro_b_stability": ones * cfg.gyro_bias_instab_dph,              # deg/hr
        "gyro_b_corr": ones * cfg.bias_corr_time_s,                       # s
        "accel_b": accel_offset_mps2_frd,                                 # m/s^2
        "accel_vrw": ones * cfg.accel_nd_mps2 / math.sqrt(2.0) * 60.0,    # m/s/sqrt(hr)
        "accel_b_stability": ones * cfg.accel_bias_instab_mg * 1e-3 * GRAVITY_STD,  # m/s^2
        "accel_b_corr": ones * cfg.bias_corr_time_s,                      # s
    }


def quantize(x: np.ndarray, lsb: float, full_scale: float) -> np.ndarray:
    """Emulate the ADC: clip to +/-full scale and round to the LSB grid.

    Done last so the output matches what the 16-bit register would hold.
    """
    max_code = 32767
    codes = np.clip(np.round(x / lsb), -max_code - 1, max_code)
    # Also respect the nominal full scale (the LSB grid already implies it for
    # these sensitivities, but be explicit in case a user overrides settings).
    return np.clip(codes * lsb, -full_scale, full_scale)
