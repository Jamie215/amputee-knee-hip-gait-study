# Architecture

## Data flow

```
hardware / simulator ──► Source ──► Recording ──► pipeline.process(rec, setup) ──► angles.csv + quality.json
   (legacy_dual G lines,            (N nodes, SI units,    per joint:
    future hub frames,               events: still,          bias → lever arms → relative orientation
    old CSVs, simulator)             reference, ...)         → axis → anatomical zero → angles
```

Everything downstream of `Recording` is the same whatever the hardware. Adding a sensor or a joint means editing a setup YAML, not code.

## Modules

| Package | Role | Key references |
|---|---|---|
| `quat.py` | Quaternion maths: (w,x,y,z), Hamilton product, `q_AB` maps B → A | |
| `model/setup.py` | Segments, joints (hinge/ball), node mapping, validation | |
| `model/recording.py` | `Recording` (common time base, per-node acc/gyr/quat/valid), `Event` | |
| `io/protocol.py` | Binary frame for the future hub (CRC-16, resync, sequence numbers) | |
| `io/storage.py` | One folder per recording (`meta.json` + `imu.csv`), `session.json` per visit | |
| `io/gaps.py` | Missing samples, short-gap fill (ported SampleGate) | |
| `io/timealign.py` | Checks the pairing offset between nodes; interpolation fallback | |
| `sources/legacy_dual_source.py` | Existing 2-board hardware: parses `G` (v2) and `D` (v1) lines | |
| `sources/legacy_csv.py` | Old `knee_*.csv` files (no gyro → legacy method only) | |
| `sources/simulator.py` | Synthetic leg with exact ground truth; used by every test | |
| `calib/gyro_bias.py` | Residual gyro bias from the still window | |
| `calib/lever_arms.py` | Joint centre in each sensor frame | Seel 2014 Eqs. 7–9 |
| `calib/hinge_axis.py` | Knee axis in each sensor frame, sign matching | Seel 2014 Eqs. 3–6 |
| `calib/anatomical_zero.py` | Goniometer anchor | |
| `calib/quality.py` | Plain-language pass/fail checks | |
| `estimation/relative.py` | Joint-constraint MEKF, forward + backward blend | Weygers 2020 Alg. 1 |
| `estimation/joint_angles.py` | Hinge: twist about the axis. Ball: flexion plus experimental abduction/rotation | |
| `estimation/orientation.py` | VQF tilt (pelvic tilt) | Laidig & Seel 2023 |
| `estimation/inclination.py` | Legacy gravity-inclination method (cross-check) | Takeda 2009-type |
| `pipeline.py` | End-to-end processing | |
| `cli.py` | `selftest`, `simulate`, `record`, `annotate`, `process`, `convert-legacy-csv` | |

## Accuracy on simulated data (tests/)
Random sensor mountings, sensor noise, residual bias, 50–100 Hz:

| Case | Result |
|---|---|
| Knee, 2 nodes at 50 Hz (existing hardware) | RMSE < 1° (test limit 3°) |
| Hip and knee chain at 100 Hz | RMSE ≈ 0.3–1.3° (test limit 2°) |
| Pelvic tilt change | RMSE ≈ 1° |
| Lying on the side (knee axis vertical) | New method ≈ 1°; legacy method fails (> 20°), as expected |
| 20 ms between the two boards' samples | Clearly larger peak errors, which is why the v2 firmware pairs samples by sequence number |

Real-world accuracy will be worse (soft tissue, strap movement). It must be measured against a goniometer and, ideally, optical motion capture (see `specifications.md`, P1–P3).

## Validating against public data (optional, not automated)
The OpenSense dataset (Al Borno et al. 2022, SimTK, about 5.5 GB) has Xsens IMU data with optical ground truth. The comparison code from Kok et al. 2026 is at github.com/daniel-om-weber/imu-joint-angle-methods-supplement.

To validate: load each IMU pair's `acc`/`gyr` into a `Recording` (100 Hz), add a reference event from the first still frames, run `process`, and compare knee flexion with `walking_IK.mot`. Not automated here, because the data host may not be reachable from every environment.
