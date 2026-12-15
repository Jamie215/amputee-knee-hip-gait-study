# Amputee knee and hip gait study: wearable IMU joint angles

Small wearable motion sensors (IMUs) measure **hip and knee angles** in people with lower-limb amputation:
- standing still, walking, sit-to-stand and on stairs
- on the intact leg, the residual limb, or prosthetic parts
- reported relative to **anatomical neutral** (set with the clinician's goniometer), not to wherever the leg happened to be at the start

This repository replaces the earlier two-board knee prototype ([DualIMU_Goniometer](https://github.com/Jamie215/DualIMU_Goniometer)). It is designed to grow from 2 sensors to many.

## How it works, in one paragraph
Each sensor measures how fast it spins (gyroscope) and the pushes it feels, including gravity (accelerometer). Two sensors on either side of a joint both "feel" the joint centre move. After removing each sensor's own swing around the joint, they must agree on that motion. Using that agreement, a filter keeps the rotation **between** the two segments accurate without a compass (Weygers et al. 2020).
- **Knee axis:** found from a short leg-circling movement (Seel et al. 2014).
- **Zero:** a clinician's goniometer reading during a still pose anchors 0° to anatomy.

The old method (difference of each segment's tilt against gravity) is kept only as a cross-check.

## Quick start
```bash
pip install -e .[dev]
```
```bash
pytest
```
```bash
gaitimu selftest
```

**Simulated data** (no hardware needed):
```bash
gaitimu simulate --setup configs/setups/hip_knee_one_leg.yaml --out data/sim1
```
```bash
gaitimu process data/sim1
```

**Existing hardware** (two Nano 33 BLE boards, wired): flash `firmware/legacy_dual` (see `firmware/README.md`), then:
```bash
gaitimu record --port /dev/ttyACM0 --setup configs/setups/two_node_knee.yaml --out data/rec1 --monitor
```
```bash
gaitimu process data/rec1 --event still:bias:0:4 --event reference:ref:5:8:knee=5 --event calibration:circles:10:30 --event activity:walk:35:300
```
Outputs: `angles.csv` (joint angles in degrees, plus validity and uncertainty) and `quality.json` (calibration checks in plain language).

**Bench check** of a hardware recording: sample rate, lost lines, matched samples and timing between the boards, each marked `ok` or `!!`, then PASS or FAIL. Add `--ruler` when both boards were taped to one ruler and swung, to measure their time offset:
```bash
gaitimu check data/rec1
```

## Session protocol (short version)
1. **Still** about 4 s: gyroscope bias.
2. **Reference pose:** hold still while the clinician measures each joint with a goniometer, and enter the reading.
3. **Calibration:** about 10–20 s of loose leg circles or figure-8s while holding the bars.
4. **Activities:** walking, sit-to-stand, stairs. Include movement bouts; long still periods weaken the method.

Details: `docs/calibration_protocol.md`.

## Documentation
| Document | Contents |
|---|---|
| `docs/architecture.md` | how the code is organised and how data flows |
| `docs/decisions.md` | why: no magnetometer, rotation between segments, goniometer zero, star hub |
| `docs/specifications.md` | engineering specifications (F/P/H/S/U/C) |
| `docs/hardware.md` | the existing two-board setup, and the planned plug-and-play hub |
| `docs/protocol.md` | the serial line format (G line) and the future hub's binary frame |
| `docs/calibration_protocol.md` | step-by-step session procedure |

## Status
| Area | State |
|---|---|
| Processing pipeline (2+ nodes, hinge and ball joints) | Done; validated on simulated data |
| v2 firmware for the existing boards | Written, **not yet tested on hardware** |
| Multi-node hub, wireless, GUI | Planned |
