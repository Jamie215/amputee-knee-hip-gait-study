"""Command line interface.

  gaitimu selftest                                   quick end-to-end check on simulated data
  gaitimu simulate --setup S --out DIR               write a simulated recording (ground truth in truth.json)
  gaitimu record   --port P --setup S --out DIR      record from the existing two-board hardware
  gaitimu annotate DIR --event KIND:NAME:T0:T1[:joint=deg,...]
  gaitimu process  DIR --setup S                     joint angles -> DIR/angles.csv + DIR/quality.json
  gaitimu check    DIR [--ruler]                     bench check: rate, lost lines, matching, timing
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
    t_first = None          # arrival of the first data line = time 0 of the saved recording
    n_last = 0
    print("Opening the port starts a collection: keep BOTH boards still for ~4 s (gyro bias). Ctrl+C to stop.")
    if args.monitor:
        print("The seconds column is recording time (0 = first saved sample): use it for event times.")
    try:
        for line in read_serial_lines(args.port, args.baud):
            now = time.monotonic()
            if line is not None:
                s = builder.add_line(line)
                if s is not None and t_first is None:
                    t_first = now
                if s is None and line.startswith("#") and args.monitor:
                    print(line.rstrip())
            if args.monitor and now - last_report >= 1.0 and builder.samples:
                S = builder.samples
                new = S[n_last:]
                n_last = len(S)
                pv = np.mean([x.periph_valid for x in new]) * 100 if new else 0
                link = [x.link_us for x in new if x.link_us > 0]
                fmt = S[-1].kind
                msg = f"{now - t_first:6.1f}s  {len(new):3d} lines/s  format={fmt}  shank valid {pv:5.1f}%"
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


def cmd_check(args) -> int:
    """Bench check of a recording: data rate, lost lines, matched samples, timing."""
    from .io.storage import load_recording
    from .io.timealign import check_pairing, rigid_lag_s

    rec = load_recording(args.recording)
    names = list(rec.nodes)
    if len(names) < 2:
        print("check needs a recording with two sensors")
        return 2
    ref, oth = rec.nodes[names[0]], rec.nodes[names[1]]
    results = []

    def line(ok, text):
        results.append(ok)
        print(f"  {'ok' if ok else '!!'}  {text}")

    print(f"{args.recording}: {len(rec)} samples, {rec.duration:.1f} s, "
          f"format {rec.meta.get('line_format', '?')}")
    dt = np.diff(rec.t)
    rate = 1.0 / np.median(dt) if len(dt) and np.median(dt) > 0 else 0.0   # board tick, not lost lines
    line(abs(rate - rec.fs) <= 0.05 * rec.fs, f"sample rate {rate:.1f} Hz (expected {rec.fs:g})")
    if rec.seq is not None:
        steps = np.diff(rec.seq.astype(np.int64)) % 65536
        lost = int(np.sum(steps[steps != 1] - 1))
        line(lost <= 0.01 * len(rec), f"{lost} lines lost on the USB link (sequence gaps)")
    pv = 100 * oth.valid.mean()
    line(pv >= 99.0, f"{names[1]} matched in {pv:.1f} % of ticks (target >= 99 %)")
    if ref.t_local is not None and oth.t_local is not None:
        r = check_pairing(ref.t_local, oth.t_local, oth.valid)
        line(bool(r.ok), f"pairing jitter {r.jitter_ms:.2f} ms, worst {r.max_abs_residual_ms:.2f} ms "
             f"(target <= 3 ms); clock drift {r.drift_ppm:.0f} ppm")
    if args.ruler:
        if ref.gyr is None or oth.gyr is None:
            line(False, "ruler test needs gyro data (G lines from the v2 firmware)")
        else:
            lag = rigid_lag_s(ref.gyr, oth.gyr, rec.fs, ref.valid & oth.valid)
            if np.isnan(lag):
                line(False, "ruler test: not enough movement; swing the ruler faster and longer")
            else:
                line(abs(lag) <= 0.003, f"ruler test: {names[1]} {'lags' if lag >= 0 else 'leads'} "
                     f"{names[0]} by {abs(lag) * 1000:.1f} ms (target <= 3 ms)")
    ok = all(results)
    print("PASS" if ok else "FAIL: see the !! lines")
    return 0 if ok else 1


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

    ck = sub.add_parser("check")
    ck.add_argument("recording")
    ck.add_argument("--ruler", action="store_true",
                    help="both sensors were fixed to one rigid object and swung: measure their time offset")
    ck.set_defaults(fn=cmd_check)

    c = sub.add_parser("convert-legacy-csv")
    c.add_argument("file")
    c.add_argument("--out", required=True)
    c.set_defaults(fn=cmd_convert_legacy)

    args = p.parse_args(argv)
    return int(args.fn(args) or 0)


if __name__ == "__main__":
    sys.exit(main())
