# CLAUDE.md: project memory

## What this project is
Wearable IMU system for the PI's amputee rehabilitation study (Parkwood, PI: Dr. Payne).
The study measures **hip and knee joint contractures** and how they affect prosthetic gait.

- **Who:** transfemoral and transtibial patients; both the amputated and intact legs.
- **What:** mainly flexion/extension. Other planes matter for the hip.
- **When:** statically and during walking, sit-to-stand and stairs.
- **Clinical threshold:** about 5° is the smallest meaningful change. Contractures run 3–25°.
- **Sessions:** recordings of 5–10 min, in visits of about 2 h.
- **Sensor sites:** lateral femur, lateral over the fibula, laterally on the leg. Prosthetic parts are also allowed.

## Key decisions (do not reverse without discussing with the user)
- **No magnetometer.** It only adds heading and is unreliable indoors (docs/decisions.md).
- **Joint angles = rotation BETWEEN segments.** We use the Weygers 2020 joint-constraint filter plus the Seel 2014 axis and lever-arm estimation. The old gravity-inclination method (the previous repo) is a **cross-check only**.
- **Anatomical zero = the clinician's goniometer reading.** It is taken during a still `reference` event. No algorithm can know where anatomical straight is.
- **N-node, setup-file driven.** Segments and joints come from `configs/setups/*.yaml`. Never hard-code thigh/shank.
- **Time alignment** uses triggered, sequence-matched sampling in the firmware. The central sends a token, both boards sample, and the pair is matched by sequence number.
- **Hardware order:**
  1. the existing 2-board wired setup (`firmware/legacy_dual`)
  2. then a star hub with I²C-mux ports and magnetic connectors (docs/hardware.md)

## Layout
- `src/gaitimu/`
  - `quat.py`: quaternion maths
  - `model/`: Setup, Recording
  - `io/`: protocol, storage, gaps, timealign
  - `sources/`: legacy_dual_source, legacy_csv, simulator, serial_source (future hub), replay
  - `calib/`: gyro_bias, lever_arms, hinge_axis, anatomical_zero, quality
  - `estimation/`: kinematics, relative (Weygers MEKF), orientation (VQF tilt), joint_angles, inclination (legacy)
  - `pipeline.py`: end-to-end processing
  - `cli.py`
- `firmware/legacy_dual/`: v2 sketches for the existing boards (G line with raw gyro + token sync)
- `configs/setups/`: two_node_knee (existing hardware), hip_knee_one_leg, transfemoral, transtibial
- `docs/`: architecture, protocol, hardware, calibration_protocol, specifications, decisions, sop_bench_test
- `tests/`: pytest; the simulator provides ground truth

## Commands
```
pip install -e .[dev]
pytest
gaitimu selftest
gaitimu simulate --setup configs/setups/hip_knee_one_leg.yaml --out data/sim1
gaitimu record --port /dev/ttyACM0 --setup configs/setups/two_node_knee.yaml --out data/rec1 --monitor
gaitimu process data/rec1 --event reference:ref:1:4:knee=5
gaitimu check data/rec1 [--ruler]     # bench check: rate, lost lines, matching, timing
```

## Conventions
- **Units:** SI inside the code (m/s², rad/s, s, m); degrees only in outputs and user-facing text.
- **Quaternions:** (w, x, y, z), Hamilton product. `q_AB` maps frame B → frame A. Frames are right-handed.
- **Lever arm `o`:** the vector from the joint centre to the sensor, in the sensor frame.
- **Every algorithm change needs a simulator-based test with ground truth** (`sources/simulator.py`). The `algorithm-change` skill has the steps.

## Constraints
- Firmware rules (BMI270 x-axis flip, no flashing from the cloud) are in `firmware/CLAUDE.md`. The `firmware-change` skill has the steps.
- Never commit recordings or patient data. `data/`, `recordings/` and `*.csv` are git-ignored.

## Hooks and permissions (`.claude/settings.json`)
- `.claude/hooks/guard-bash.sh` blocks `git push` to `main`, `git add -f`, and commits that stage `*.csv`, `*.bin`, `data/` or `recordings/` (test fixtures in `tests/data/*.csv` are allowed). If it blocks a commit, unstage the file with `git restore --staged <file>`.
- `pytest` and the `gaitimu selftest/simulate/process` commands run without a permission prompt.

## Skills (`.claude/skills/`)
- `algorithm-change`: change an algorithm and prove it against simulator ground truth.
- `firmware-change`: change the sketches or the serial/UART format, and hand over flashing steps.

## Pointers
- `docs/decisions.md` and `docs/specifications.md`
- Literature and design notes (Claude Doc): https://claude.ai/artifact/Nw5kHWKC9bCkzNeBWSDmXX
- Previous prototype and history: https://github.com/Jamie215/DualIMU_Goniometer (README, Project_Handover, static test FINDINGS)
