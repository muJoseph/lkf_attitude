# Simulated LSM6DSOX IMU data for the LKF showcase

Generates a CSV of accelerometer + gyroscope data for an IMU on a **hovering drone**,
with optional perturbations (tilt bumps, wobble, wind gusts, vibration) that exercise
the linear Kalman filter in `../src` (and the QSPICE showcase in `../lkf_sim`). The motion and sensor errors come from
[Aceinna/gnss-ins-sim](https://github.com/Aceinna/gnss-ins-sim); the sensor numbers come
from the [LSM6DSOX datasheet](https://www.st.com/en/mems-and-sensors/lsm6dsox.html).

The CSV is meant to be fed to the `lkf_imu_lite` driver inside a QSPICE DLL block
(that wrapper is not part of this folder). A Tk viewer shows the sensor axes moving against
gravity in a North-West-Up world.

![viewer](docs/viewer_hover_gusts.png)

## Layout

```
imu_sim/
  imu_sim/            python package (generator, sensor model, viewer, CLI)
  scenarios/          example scenario JSONs (hover_clean, hover_gusts, hover_gusts_ortho, hover_rpy_steps, hover_mission, hover_stress, …)
  docs/               screenshots
  output/             generated data (git-ignored): <scenario>/imu.csv, meta.json, motion_def.csv, pwl/
  requirements.txt    pinned dependencies
  setup_env.ps1       one-shot venv + install + self-test
  generate_imu.bat    interactive Windows launcher (pick a preset, generate)
```

## Install (Windows, Python 3.10+; tested on 3.13)

Needs `git` on PATH, because gnss-ins-sim is not on PyPI and is installed from GitHub.

```powershell
cd imu_sim
powershell -ExecutionPolicy Bypass -File .\setup_env.ps1
```

or manually:

```powershell
python -m venv .venv
.\.venv\Scripts\python -m pip install -r requirements.txt
.\.venv\Scripts\python -m imu_sim selftest
```

Tested with numpy 2.5, scipy 1.18, matplotlib 3.11, gnss-ins-sim commit `966ff27`.
The viewer needs Tk (included with the python.org installer).

All commands below run from `imu_sim` with the venv python, e.g.
`.\.venv\Scripts\python -m imu_sim ...` (or activate the venv first).

## Usage

### Interactive launcher (Windows)

After `setup_env.ps1`, double-click `generate_imu.bat` (or run it from a terminal).
It lists every `scenarios/*.json` preset, asks which to generate, then optionally
offers `--view` (open the Tk viewer) and `--pwl` (export QSPICE PWL files).
It always uses `.\.venv\Scripts\python.exe` from this folder, so the working
directory does not matter. New scenario JSON files show up in the menu automatically.

### CLI

```powershell
# Generate (preset name from scenarios/, or a path). Writes output/<name>/imu.csv
python -m imu_sim generate hover_gusts
python -m imu_sim generate hover_gusts --view          # ...and open the viewer

# Quick overrides without editing the JSON
python -m imu_sim generate hover_gusts --duration 120 --odr 208 --seed 5 --frame frd -o output\my_run

# Per-axis files for QSPICE PWL sources (see "Feeding QSPICE" below)
python -m imu_sim generate hover_gusts --pwl           # generate + export to output\hover_gusts\pwl
python -m imu_sim export-pwl output\hover_gusts --truth

# Viewer on its own (empty window, or a CSV / output directory)
python -m imu_sim view
python -m imu_sim view output\hover_gusts

# Headless PNG of the viewer at t = 9.5 s
python -m imu_sim view output\hover_gusts --snapshot out.png --at 9.5

# Sanity checks, and the list of perturbation kinds
python -m imu_sim selftest
python -m imu_sim kinds
```

Generation takes a few seconds per minute of simulated time (gnss-ins-sim is pure Python).

### Viewer

* Gray dashed axes N / W / U are the fixed world; **magenta arrow = gravity** (down).
* The box is the sensor with its own axes: **x red, y green, z blue**. The pink face is the +x (forward) face.
* **Orange arrow** = measured accelerometer vector (specific force, g) drawn in the sensor frame.
  It points up with length 1 g in a calm hover and bends/stretches with gusts.
* **Z-axis trail** shows how the sensor Z tip wanders around vertical.
* Right side: accel, gyro and truth attitude with a moving cursor. Drag the slider to scrub.
* **Tilt exaggeration** scales roll/pitch for *drawing only* (hover tilts are a few degrees).
  Every control has a `?` tooltip.
* **Generate scenario…** runs the generator on a JSON of your choice and loads the result.

## Supported scenarios

Preset names match `scenarios/<name>.json`. Pass the name to `python -m imu_sim generate …`
or pick it from `generate_imu.bat`. All of these use `body_frame: flu` unless you override
with `--frame`.

| Preset | Duration | ODR | Use for |
|---|---|---|---|
| `hover_clean` | 30 s | 104 Hz | Baseline noise/bias only; tune filter variances first |
| `hover_gusts` | 60 s | 104 Hz | Realistic hover: jitter, tilt bumps, a few wind gusts |
| `hover_gusts_ortho` | 95 s | 104 Hz | Same as `hover_gusts`, then delayed gusts on every axis |
| `hover_rpy_steps` | 75 s | 104 Hz | Isolated roll / pitch / yaw steps, then back to hover |
| `hover_mission` | 110 s | 104 Hz | RPY steps, then orthogonal gusts, then settle |
| `hover_stress` | 45 s | 208 Hz | Hard stress: tilted start, vib tone, bad accel tilt |
| `orientation_check` | 20 s | 104 Hz | Noiseless sign/axis check for the QSPICE block |

### `hover_clean`

Perfect hover with only LSM6DSOX-like sensor noise and turn-on bias. No motion
perturbations. Start here to set `g_var` / `phi_accel_var` before adding dynamics.

### `hover_gusts`

Controller jitter (`tilt_noise` on all axes), a roll pulse, a pitch pulse, a roll
wobble (`tilt_sine`), then lateral wind (`accel_pulse` on y then x) and a vertical
bob (`accel_sine` on z). Light motor vibration throughout.

### `hover_gusts_ortho`

Extends `hover_gusts` (same seed and early timeline through the first y/x gusts and
z bob). After a short pause, additional `accel_pulse` events hit `+/-x`, `+/-y`, and
`+/-z` so the accelerometer update sees wind on every orthogonal direction.

### `hover_rpy_steps`

Commanded attitude axis-by-axis, then settle to level hover:

1. Roll +12° then −8°
2. Pitch +10° then −15°
3. Yaw +25° (CCW in FLU) then −30° (CW)

Each `tilt_pulse` returns to the hover baseline after its window, so the end of the
run is normal hover with only jitter. Good for checking gyro tracking and Euler
signs one axis at a time.

### `hover_mission`

Combined showcase: the same style of unequal RPY steps as `hover_rpy_steps`, a brief
settle, then orthogonal wind gusts on both signs of x/y/z, then quiet hover for
filter recovery. Longer (~110 s) single-file demo reel.

### `hover_stress`

Starts at roll +10° / pitch −8°. Higher ODR (208 Hz) and full scale, motor-like
vibration tone, fast pitch wobble, a large roll pulse, and sustained lateral
`accel_pulse` pairs (so accelerometer tilt is wrong while moving). Exercises where
the small-angle lite filter assumptions break down.

### `orientation_check`

Sensor errors off (`quantize` false, noise/bias/scale/instability zeroed). Starts
tilted roll +10° / pitch −5° (unequal so an ax/ay swap or sign error shows up), then
positive roll and pitch pulses. Meant for verifying the `lkf_attitude` QSPICE
wrapper’s axis/sign/units wiring against truth — not for noise tuning.

## Scenario files

JSON; unknown keys are rejected with a message listing the valid ones. A key named `_comment`
is ignored. See `scenarios/` for complete examples.

| Key | Default | Meaning |
|---|---|---|
| `name` | `hover` | Output folder name |
| `duration_s` | 30 | Length of the run |
| `seed` | 1 | Seeds noise, bias draws and `tilt_noise` (same seed gives the same file) |
| `body_frame` | `flu` | `flu` or `frd`, see [Frames](#frames-and-sign-conventions) |
| `location` | 40.0, -75.0, 0 | `{lat_deg, lon_deg, alt_m}`; sets local gravity and Earth rate |
| `initial_attitude_deg` | `[0,0,0]` | `[roll, pitch, yaw]` at t = 0 (use it to start the filter far from level) |
| `sensor` | LSM6DSOX typical | See below |
| `vibration` | none | See below |
| `perturbations` | `[]` | List, see below |

### `sensor`

| Key | Default | Meaning |
|---|---|---|
| `odr_hz` | 104 | Output data rate, one of 12.5, 26, 52, 104, 208, 416, 833, 1666, 3332, 6664. Also the CSV rate |
| `accel_fs_g` / `gyro_fs_dps` | 2 / 250 | Full scales: they set the LSB size and the clipping level |
| `quantize` | true | Round to the 16-bit LSB and clip to full scale |
| `sim_oversample` | 8 | gnss-ins-sim runs at `odr * this`, then outputs are averaged down. See [How it works](#how-it-works) |
| `gyro_noise_mdps_rt_hz` | 3.8 | Datasheet rate noise density |
| `accel_noise_ug_rt_hz` | auto | Datasheet value for the chosen full scale (70/75/80/110 ug/rtHz); set >0 to override |
| `accel_offset_mg` / `gyro_offset_dps` | 20 / 1 | Datasheet zero-g / zero-rate limits; each unit's turn-on bias is drawn from these (limit = 2 sigma, clipped) |
| `gyro_scale_error_pct` | 1 | Datasheet sensitivity tolerance (gyro) |
| `gyro_bias_instab_dph` / `accel_bias_instab_mg` / `bias_corr_time_s` | 10 / 0.2 / 100 | **Assumed**: ST does not specify bias instability. First-order Gauss-Markov drift |

### `vibration`

Always-on sensor-level disturbance (e.g. motors), added by gnss-ins-sim before averaging.

| Key | Meaning |
|---|---|
| `accel_rms_g`, `gyro_rms_dps` | `[x,y,z]` white vibration RMS |
| `tone_hz`, `accel_tone_g`, `gyro_tone_dps` | One sinusoidal tone and its `[x,y,z]` amplitudes. gnss-ins-sim allows one model per sensor, so a tone replaces the random vibration on that sensor |

The block averaging acts like the sensor's low-pass, so a tone near or above the ODR is
attenuated rather than aliased realistically. Keep tones below ODR/2 if you want them visible.

### `perturbations`

Everything is summed on top of a perfect hover. Angles are in the scenario's `body_frame`
convention. Run `python -m imu_sim kinds` for this list.

| `kind` | `axis` | `amplitude` | Notes |
|---|---|---|---|
| `tilt_pulse` | roll / pitch / yaw | deg | Smooth bump (raised-cosine edges) held for `duration_s`. Stick tap, gust torque |
| `tilt_sine` | roll / pitch / yaw | deg (peak) | `freq_hz` oscillation inside the window. Prop-wash wobble |
| `tilt_noise` | roll / pitch / yaw | deg RMS | Band-limited random (`freq_hz` = bandwidth). Controller jitter. Optional `seed` |
| `accel_pulse` | x / y / z | m/s^2 | Body-frame linear acceleration; `return_to_rest` (default true) adds a mirrored pulse so net velocity change is zero |
| `accel_sine` | x / y / z | m/s^2 (peak) | Shaking / bobbing; use whole cycles in the window so velocity doesn't drift |

Common fields: `start_s`, `duration_s`, `ramp_s` (edge length, default `min(0.25 s, duration/2)`).
Why smooth edges: a hard step would need infinite angular acceleration and create a spike in the gyro.

**What exercises the filter:** `tilt_*` perturbations test gyro tracking and noise tuning, while
`accel_*` perturbations corrupt the accelerometer tilt measurement (it assumes only gravity), so
the filter must trust the gyro and the `accel_var` setting matters. Start tilted with
`initial_attitude_deg` to check convergence. `hover_stress.json` combines all of these.

Only external `accel_pulse` / `accel_sine` events drive the `disturbance_active` CSV / PWL /
viewer flag; commanded `tilt_*` maneuvers do not (see CSV format).

## Frames and sign conventions

| | `flu` (default) | `frd` |
|---|---|---|
| Sensor axes | x forward, y left, z up | x forward, y right, z down |
| World | NWU (X north, Y west, Z up) | NED |
| Level accel reads | `(0, 0, +1 g)`, like an LSM6DSOX lying flat | `(0, 0, -1 g)` |
| Positive roll | right side down | right side down |
| Positive pitch | nose **down** | nose **up** |
| Positive yaw | counter-clockwise from above | clockwise from above |

Truth Euler angles in the CSV are ZYX (yaw, pitch, roll) *in the chosen convention*, so they are
consistent with the sensor axes (integrating gyro gives the same signs). The viewer always draws
an NWU world for both. Tilt from accelerometer (valid only when linear acceleration << g),
which is what the filter's update step needs:

```
flu:  roll = atan2( ay,  az)   pitch = atan2(-ax, sqrt(ay^2 + az^2))
frd:  roll = atan2(-ay, -az)   pitch = atan2( ax, sqrt(ay^2 + az^2))
```

(`imu_sim.frames.tilt_from_accel` implements both; `selftest` checks them against truth.)
Pick the frame that matches the formulas in your DLL wrapper.

## CSV format (`output/<name>/imu.csv`)

Header row, then one row per sample at the ODR.

| Column(s) | Unit | Description |
|---|---|---|
| `t_s` | s | Time of the end of each averaging block (first sample is at ~`7/(8*ODR)`) |
| `ax_g, ay_g, az_g` | g | Simulated accelerometer: noise, bias, quantization, clipping |
| `gx_dps, gy_dps, gz_dps` | deg/s | Simulated gyroscope (same errors, plus scale error) |
| `roll_deg, pitch_deg, yaw_deg` | deg | **Truth** attitude, same time base as the sensor columns |
| `ref_ax_g ... ref_gz_dps` | g, deg/s | Noise-free sensor values (for debugging) |
| `disturbance_active` | 0/1 | High while an *external* disturbance (gust) is applied (see below) |

### `disturbance_active`

Boolean marker for correlating the accelerometer gate / NIS plots with known **external**
disturbances (e.g. a wind gust shoving the craft). It is **1** only while an
`accel_pulse` or `accel_sine` window covers the sample.

Commanded attitude (`tilt_pulse` / `tilt_sine` / `tilt_noise`) is coordinated craft motion,
not an external disturbance, so it stays **0**. Sensor `vibration` also stays **0**.

For `accel_pulse` with `return_to_rest: true` (the default), the cancel pulse that follows is
included, so the flag stays high for `2 * duration_s`. The Tk viewer plots this as a fourth
time-series row; regenerate old CSVs to get the column (older files load with the flag as 0).

`meta.json` records the frame, units, seed, the drawn per-unit offsets and scale errors, and
the full scenario. `motion_def.csv` is the exact gnss-ins-sim input, for reproducibility.

## Feeding QSPICE (PWL voltage sources)

QSPICE's PWL voltage source can load a file with two columns (time, value), comma or space
separated, **no header line**. `imu.csv` has a header and many columns, so use the exporter, which
writes one file per channel:

```powershell
python -m imu_sim export-pwl output\hover_gusts          # -> output\hover_gusts\pwl\
```

| File | Content | Unit |
|---|---|---|
| `ax.csv`, `ay.csv`, `az.csv` | simulated accelerometer | g |
| `gx.csv`, `gy.csv`, `gz.csv` | simulated gyroscope | deg/s |
| `disturbance_active.csv` | external disturbance (gust) window open (always exported) | 0 / 1 |
| `roll.csv`, `pitch.csv`, `yaw.csv` (with `--truth`) | truth attitude, to compare with the filter output | deg |

Create six PWL voltage sources and point each at its file (check the QSPICE Help for the PWL
file option syntax and how relative paths are resolved). The source emits the number as
"volts", so the DLL should treat its inputs as g and deg/s. Set the transient stop time to
at least `duration_s`; after the last point a PWL source holds its last value.

Options:

* `--time-mode grid` (default): sample *k* is stamped `k / ODR`, starting at t = 0. Clock
  edges of period `1/ODR` then land exactly on the data points. This shifts everything
  earlier by 7/8 of a sample (a constant ~8 ms at 104 Hz); truth is shifted identically.
* `--time-mode raw`: keep the `imu.csv` timestamps, `(k + 7/8) / ODR`, and prepend a `t = 0` row
  repeating the first value.
* `-o DIR`: output folder (default `<csv folder>/pwl`).

Between points PWL interpolates linearly, so sample the inputs in the DLL on a clock edge
rather than continuously.

### Notes for the filter / QSPICE side

* Sample period is `1/odr_hz`, which is the `lkf_imu_lite_cfg_t.T` value. Gyro already in deg/s,
  matching `lkf_imu_lite_predict_in_t.g_dps`.
* Rough variance starting points at ODR = 104 Hz (hover, no vibration): gyro sigma =
  `3.8e-3 * sqrt(ODR/2)` = 0.027 deg/s, so `g_var` ~ 7.5e-4 (deg/s)^2. Accel tilt sigma
  ~ `sigma_a[g]` rad ~ 0.03 deg, so `phi_accel_var` ~ 1e-3 deg^2 before vibration. Raise them for
  `hover_gusts` / `hover_stress`; tuning that is the point of the demo.
* Turn-on gyro bias can be up to ~1 dps, much larger than the noise. The lite filter has no
  bias state, so expect a steady-state lag that depends on the accel/gyro variance ratio.
  `hover_clean` is the baseline for seeing this.
* `lkf_imu_lite` treats gyro x/y as roll/pitch rates, which holds for small angles.
  `hover_stress` (up to ~20 deg tilt) shows where this breaks down.

## How it works

1. **Scenario to profiles.** Perturbations are summed into roll/pitch/yaw and extra body
   acceleration, sampled at the ODR.
2. **Profiles to gnss-ins-sim commands.** The profile is differentiated into type-1 *rate*
   commands (Euler rates and body acceleration per sample). Absolute-target command types go
   through gnss-ins-sim's PD controller and might not finish in time, which would distort the
   profile.
3. **gnss-ins-sim** does the strapdown kinematics (gravity, Earth rate, Euler-rate to
   body-rate coupling) and adds white noise, constant bias and Gauss-Markov bias drift.
   Its path generator low-passes the commands with a one-pole filter per internal step, so the
   sim runs at `odr * sim_oversample` to keep that smoothing to a few ms. The **truth is
   taken from the realized motion**, so it always matches the sensor data.
4. **Post-processing.** Block-average by `sim_oversample` (this is the decimation filter),
   apply gyro scale error, convert FRD to the chosen frame and units, quantize and save.

Noise-density conversion: datasheet densities are one-sided PSDs; gnss-ins-sim's ARW/VRW is
`sqrt(PSD/2)`. After averaging, `sigma_out = ND * sqrt(ODR/2)`. `selftest` confirms this
(27.4 mdps and 0.505 mg at 104 Hz, 2 g).

## Limitations

* **Rigid-body hover model.** The sensor measures gravity plus only the accelerations you
  inject. A real quadrotor's accelerometer reads only thrust along its own Z while it tilts to
  move sideways, so it can't see tilt during maneuvers. Use `accel_pulse` / `accel_sine` to
  approximate the resulting tilt-measurement error; a thrust-coupled model is not implemented.
* Not modeled: temperature drift, cross-axis sensitivity / misalignment, accel scale error,
  g-sensitivity, the sensor's internal filter bandwidth beyond the block average.
* Earth rotation (~0.004 deg/s) is in the gyro because gnss-ins-sim runs in the NED reference frame.
* gnss-ins-sim uses numpy's global RNG, so runs are reproducible for a given seed but not
  thread-safe; the viewer's Generate button runs one at a time.

## Python API

```python
from imu_sim import Scenario, Perturbation
from imu_sim.generator import generate

sc = Scenario.from_json("scenarios/hover_gusts.json")
sc.perturbations.append(Perturbation("tilt_pulse", "pitch", start_s=20, duration_s=2, amplitude=10))
ds = generate(sc)            # ImuDataset: t_s, accel_g, gyro_dps, att_deg, ref_*, meta
ds.save("output/custom")
```
