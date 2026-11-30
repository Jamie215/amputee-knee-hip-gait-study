"""Command line interface.

  gaitimu selftest                                   quick end-to-end check on simulated data
  gaitimu simulate --setup S --out DIR               write a simulated recording (ground truth in truth.json)
  gaitimu record   --port P --setup S --out DIR      record from the existing two-board hardware
  gaitimu annotate DIR --event KIND:NAME:T0:T1[:joint=deg,...]
  gaitimu process  DIR --setup S                     joint angles -> DIR/angles.csv + DIR/quality.json
  gaitimu convert-legacy-csv FILE --out DIR          old knee_*.csv -> recording folder

Event kinds: still (gyro bias), reference (goniometer pose; give joint=deg), calibration
(leg circling), activity (walking, stairs, sit-stand...), flexion_check (operator bends
the joint, fixes which way is flexion).
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np


def _parse_event(spec: str):
    from .model.recording import Event

    parts = spec.split(":")
    if len(parts) < 4:
        raise argparse.ArgumentTypeError("event must be KIND:NAME:T0:T1[:joint=deg,...]")
    kind, name, t0, t1 = parts[:4]
    data = {}
    if len(parts) > 4 and parts[4]:
        for kv in parts[4].split(","):
            k, v = kv.split("=")
            data[k.strip()] = float(v)
    return Event(name, kind, float(t0), float(t1), data)


def cmd_selftest(args) -> int:
    from .model.setup import Joint, Segment, Setup
    from .pipeline import process
    from .sources.simulator import Protocol, SimConfig, simulate

    setup = Setup("selftest", [Segment("thigh", "thigh"), Segment("shank", "shank")],
                  [Joint("knee", "thigh", "shank", "hinge")], hardware="simulated", sample_rate_hz=50)
    rec, truth = simulate(setup, Protocol(walk_s=20), SimConfig(fs=50, seed=3))
    res = process(rec, setup)
    err = res.angles["knee_flex_deg"].to_numpy() - truth.joint_angles_deg["knee"]["flex"]
    rmse = float(np.sqrt(np.mean(err[rec.t > 5] ** 2)))
    ok = rmse < 3.0
    print(res.report())
    print(f"selftest knee RMSE vs ground truth: {rmse:.2f} deg -> {'PASS' if ok else 'FAIL'}")
    return 0 if ok else 1


def cmd_simulate(args) -> int:
    from .io.storage import save_recording
    from .model.setup import load_setup
    from .sources.simulator import Protocol, SimConfig, simulate

    setup = load_setup(args.setup)
    rec, truth = simulate(setup, Protocol(walk_s=args.walk_s, body_roll_deg=args.roll),
                          SimConfig(fs=args.fs or setup.sample_rate_hz, seed=args.seed))
    out = save_recording(rec, args.out)
    with open(out / "truth.json", "w") as f:
        json.dump({"joint_angles_deg": {j: {k: v.tolist() for k, v in d.items()}
                                        for j, d in truth.joint_angles_deg.items()},
                   "lever_arms_m": {j: [o.tolist() for o in v] for j, v in truth.lever_arms.items()}}, f)
    print(f"simulated {rec.duration:.0f} s, {len(rec.nodes)} nodes -> {out}")
    return 0


def cmd_record(args) -> int:
    from .io.storage import save_recording
    from .model.setup import load_setup
    from .sources.legacy_dual_source import LegacyRecordingBuilder, read_serial_lines

    setup = load_setup(args.setup)
    if setup.hardware != "legacy_dual":
        print("record currently supports the existing two-board hardware (hardware: legacy_dual)")
        return 2
    builder = LegacyRecordingBuilder(setup)
    t_start = time.monotonic()
    last_report = t_start
    n_last = 0
    print("Opening the port starts a collection: keep BOTH boards still for ~4 s (gyro bias). Ctrl+C to stop.")
    try:
        for line in read_serial_lines(args.port, args.baud):
            now = time.monotonic()
            if line is not None:
                s = builder.add_line(line)
                if s is None and line.startswith("#") and args.monitor:
                    print(line.rstrip())
            if args.monitor and now - last_report >= 1.0 and builder.samples:
                S = builder.samples
                new = S[n_last:]
                n_last = len(S)
                pv = np.mean([x.periph_valid for x in new]) * 100 if new else 0
                link = [x.link_us for x in new if x.link_us > 0]
                fmt = S[-1].kind
                msg = f"{now - t_start:6.1f}s  {len(new):3d} lines/s  format={fmt}  shank valid {pv:5.1f}%"
                if link:
                    msg += f"  {'pair' if fmt == 'G' else 'age'} {np.median(link) / 1000:.1f} ms"
                if fmt == "D":
                    msg += "  (no gyro: flash firmware/legacy_dual for the new method)"
                print(msg)
                last_report = now
            if args.duration and now - t_start >= args.duration:
                break
    except KeyboardInterrupt:
        pass
    if not builder.samples:
        print("no data received (check the port and that the central runs the v2 firmware)")
        return 1
    rec = builder.build({"label": args.label})
    for spec in args.event or []:
        rec.events.append(_parse_event(spec))
    out = save_recording(rec, args.out)
    print(f"saved {len(rec)} samples ({rec.duration:.1f} s) -> {out}")
    return 0


def cmd_annotate(args) -> int:
    from .io.storage import load_recording, save_recording

    rec = load_recording(args.recording)
    for spec in args.event:
        rec.events.append(_parse_event(spec))
    save_recording(rec, args.recording)
    for e in rec.events:
        print(f"  {e.kind:13s} {e.name:15s} {e.t_start:7.2f}-{e.t_end:7.2f} s {e.data or ''}")
    return 0


def cmd_process(args) -> int:
    from .io.storage import load_recording
    from .model.setup import Setup, load_setup
    from .pipeline import process

    rec = load_recording(args.recording)
    setup = load_setup(args.setup) if args.setup else Setup.from_dict(rec.meta["setup"])
    for spec in args.event or []:
        rec.events.append(_parse_event(spec))
    res = process(rec, setup, two_pass=not args.forward_only)
    out_dir = Path(args.recording)
    res.angles.to_csv(out_dir / "angles.csv", index=False, float_format="%.4f")
    with open(out_dir / "quality.json", "w") as f:
        json.dump(res.to_dict(), f, indent=2, default=str)
    print(res.report())
    print(f"-> {out_dir / 'angles.csv'}, {out_dir / 'quality.json'}")
    return 0


def cmd_convert_legacy(args) -> int:
    from .io.storage import save_recording
    from .sources.legacy_csv import load_legacy_csv

    rec = load_legacy_csv(args.file)
    out = save_recording(rec, args.out)
    print(f"converted {len(rec)} samples -> {out} (no gyro: legacy method only)")
    return 0


def main(argv=None) -> int:
    p = argparse.ArgumentParser(prog="gaitimu", description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)

    sub.add_parser("selftest").set_defaults(fn=cmd_selftest)

    s = sub.add_parser("simulate")
    s.add_argument("--setup", required=True)
    s.add_argument("--out", required=True)
    s.add_argument("--fs", type=float)
    s.add_argument("--seed", type=int, default=1)
    s.add_argument("--walk-s", type=float, default=60.0)
    s.add_argument("--roll", type=float, default=0.0, help="body roll in degrees (90 = lying on the side)")
    s.set_defaults(fn=cmd_simulate)

    r = sub.add_parser("record")
    r.add_argument("--port", required=True)
    r.add_argument("--setup", required=True)
    r.add_argument("--out", required=True)
    r.add_argument("--baud", type=int, default=115200)
    r.add_argument("--duration", type=float, default=0.0, help="seconds (0 = until Ctrl+C)")
    r.add_argument("--monitor", action="store_true", help="print link health once a second")
    r.add_argument("--label", default="")
    r.add_argument("--event", action="append", help="KIND:NAME:T0:T1[:joint=deg,...]")
    r.set_defaults(fn=cmd_record)

    a = sub.add_parser("annotate")
    a.add_argument("recording")
    a.add_argument("--event", action="append", required=True)
    a.set_defaults(fn=cmd_annotate)

    pr = sub.add_parser("process")
    pr.add_argument("recording")
    pr.add_argument("--setup")
    pr.add_argument("--event", action="append")
    pr.add_argument("--forward-only", action="store_true", help="no backward pass (closer to live behaviour)")
    pr.set_defaults(fn=cmd_process)

    c = sub.add_parser("convert-legacy-csv")
    c.add_argument("file")
    c.add_argument("--out", required=True)
    c.set_defaults(fn=cmd_convert_legacy)

    args = p.parse_args(argv)
    return int(args.fn(args) or 0)


if __name__ == "__main__":
    sys.exit(main())
