"""Command-line entry point: ``python -m imu_sim <generate|view|selftest|kinds>``."""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent.parent          # .../imu_sim (repo package root)
SCENARIO_DIR = HERE / "scenarios"
OUTPUT_DIR = HERE / "output"


def _resolve_scenario(arg: str) -> Path:
    """Accept a path, or a bare preset name from scenarios/ (with or without .json)."""
    p = Path(arg)
    if p.exists():
        return p
    cand = SCENARIO_DIR / (arg if arg.endswith(".json") else arg + ".json")
    if cand.exists():
        return cand
    raise SystemExit(f"scenario not found: {arg} (looked in {SCENARIO_DIR})")


def _cmd_generate(args: argparse.Namespace) -> int:
    from .generator import generate
    from .scenario import Scenario

    sc = Scenario.from_json(_resolve_scenario(args.scenario))
    # CLI overrides: handy for sweeps without editing the JSON.
    if args.duration is not None:
        sc.duration_s = args.duration
    if args.seed is not None:
        sc.seed = args.seed
    if args.frame is not None:
        sc.body_frame = args.frame
    if args.odr is not None:
        sc.sensor.odr_hz = args.odr
        sc.sensor.__post_init__()      # re-validate

    out_dir = Path(args.output) if args.output else OUTPUT_DIR / sc.name
    print(f"Generating '{sc.name}': {sc.duration_s:g} s @ {sc.sensor.odr_hz:g} Hz, "
          f"{sc.body_frame.upper()} frame, {len(sc.perturbations)} perturbation(s)...")
    ds = generate(sc)
    csv_path = ds.save(out_dir)
    print(f"Wrote {csv_path} ({len(ds.t_s)} samples)")
    if args.pwl:
        _export_and_report(csv_path, None, "grid", False)
    if args.view:
        from .viewer import run_viewer
        run_viewer(csv_path)
    return 0


def _export_and_report(csv: Path, out_dir, time_mode: str, truth: bool) -> None:
    from .pwl import export_pwl

    files = export_pwl(csv, out_dir, time_mode=time_mode, include_truth=truth)
    print(f"Wrote {len(files)} PWL files to {files[0].parent}: " + ", ".join(f.name for f in files))


def _cmd_export_pwl(args: argparse.Namespace) -> int:
    _export_and_report(Path(args.csv), args.output, args.time_mode, args.truth)
    return 0


def _cmd_view(args: argparse.Namespace) -> int:
    from .viewer import run_viewer

    path = Path(args.csv) if args.csv else None
    if path is not None and path.is_dir():
        path = path / "imu.csv"
    run_viewer(path, snapshot=args.snapshot, snapshot_time=args.at)
    return 0


def _cmd_selftest(_: argparse.Namespace) -> int:
    from .selftest import run
    return run()


def _cmd_kinds(_: argparse.Namespace) -> int:
    from .scenario import PERTURBATION_KINDS
    for k, v in PERTURBATION_KINDS.items():
        print(f"{k:12s} {v}")
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="imu_sim", description=__doc__)
    sub = ap.add_subparsers(dest="cmd", required=True)

    g = sub.add_parser("generate", help="generate IMU CSV from a scenario JSON")
    g.add_argument("scenario", help="path to a scenario JSON, or a preset name in scenarios/")
    g.add_argument("-o", "--output", help="output directory (default: output/<scenario name>)")
    g.add_argument("--duration", type=float, help="override duration_s")
    g.add_argument("--odr", type=float, help="override sensor.odr_hz")
    g.add_argument("--seed", type=int, help="override seed")
    g.add_argument("--frame", choices=["flu", "frd"], help="override body_frame")
    g.add_argument("--view", action="store_true", help="open the 3D viewer afterwards")
    g.add_argument("--pwl", action="store_true",
                   help="also write per-axis QSPICE PWL files to <output>/pwl (see export-pwl)")
    g.set_defaults(func=_cmd_generate)

    e = sub.add_parser("export-pwl", help="split imu.csv into per-axis 2-column files for QSPICE PWL sources")
    e.add_argument("csv", help="imu.csv or the directory containing it")
    e.add_argument("-o", "--output", help="output directory (default: <csv dir>/pwl)")
    e.add_argument("--time-mode", choices=["grid", "raw"], default="grid",
                   help="grid: sample k at k/ODR, starting at t=0 (default). "
                        "raw: keep imu.csv timestamps and prepend a t=0 row")
    e.add_argument("--truth", action="store_true", help="also export truth roll/pitch/yaw (deg)")
    e.set_defaults(func=_cmd_export_pwl)

    v = sub.add_parser("view", help="open the 3D viewer (optionally on a CSV or output dir)")
    v.add_argument("csv", nargs="?", help="imu.csv or the directory containing it")
    v.add_argument("--snapshot", help="save a PNG of the viewer at --at seconds and exit")
    v.add_argument("--at", type=float, default=0.0, help="time for --snapshot, seconds")
    v.set_defaults(func=_cmd_view)

    s = sub.add_parser("selftest", help="check frames, noise levels and gravity")
    s.set_defaults(func=_cmd_selftest)

    k = sub.add_parser("kinds", help="list perturbation kinds")
    k.set_defaults(func=_cmd_kinds)

    args = ap.parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    sys.exit(main())
