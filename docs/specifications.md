# Engineering specifications

Each row reads "The prototype shall…". Values marked (proposed) still need the PI's agreement. Source: meeting notes 2026-11-30 and the literature and design notes.

| ID | The prototype shall… | Target | Verify by | Status |
|---|---|---|---|---|
| F1 | measure hip and knee flexion/extension | both joints, both legs | functional test | software ✓ (hip needs a pelvis node) |
| F2 | report angles relative to anatomical neutral | goniometer anchor | static vs goniometer | software ✓ |
| F3 | measure statically and during movement | standing, gait, sit-stand, stairs | protocol trial | software ✓ |
| F4 | measure pelvic tilt against gravity | sagittal tilt change | inclinometer | software ✓ |
| F5 | mount on body or prosthetic parts | skin, socket, pylon | fit trial | to test |
| F6 | not require precise sensor alignment | any orientation | random-mount test | ✓ (simulated) |
| F7 | work without a magnetometer | accel + gyro only | design | ✓ |
| F8 | guide calibration with a pass/fail check | weak calibrations flagged | poor-calibration trial | report ✓, GUI to do |
| P1 | static accuracy | ≤ 5° RMSE vs goniometer, 0–120° (proposed) | rig + human poses | to test |
| P2 | dynamic accuracy | ≤ 5° RMSE vs motion capture in gait (proposed) | optical / electrogoniometer | to test |
| P3 | repeatability across sessions | SEM ≤ 2–3°, ICC ≥ 0.9 (proposed) | repeat sessions | to test |
| P4 | no drift over a recording | ≤ 1° over 10 min (proposed; recordings are 5–10 min) | full-length protocol | to test |
| P5 | low noise at rest | SD ≤ 0.1° | static hold | old prototype ≈ 0.01° |
| P6 | sample fast enough for gait | 50 Hz now; 100 Hz target | timestamps | 50 Hz |
| P7 | time-align nodes | ≤ 10 ms, target ≤ 3 ms | `gaitimu check` (board clocks) and `gaitimu check --ruler` (rigid-ruler swing) | firmware v2 written |
| P8 | deliver data reliably | ≥ 99 % valid; losses detectable | sequence numbers | ✓ design |
| H1 | connect units | wired (magnetic connectors to explore) | build | existing wired |
| H2 | support 2–5+ nodes | 5 for transtibial, 4–5 transfemoral | build | 2 now; hub planned |
| H4 | be small, light, safe to wear | (proposed) ≤ 50×30×20 mm, ≤ 30 g/node | measure | to do |
| H5 | attach rigidly | ≤ 2° slip per session (proposed) | before/after check | to test |
| H6 | stream raw sensor data | gyro + accel + timestamps + seq | format check | v2 G line |
| H8 | tolerate sensor faults | bad samples flagged, auto-recovery | fault injection | ported from v1 |
| S1 | magnetometer-free joint-constraint method | Weygers-style | simulator, OpenSense | ✓ simulator |
| S2 | estimate axis and lever arms from movement | ≤ 20 s calibration (proposed) | bench rig | ✓ simulator |
| S3 | accept the goniometer reference | one value per joint per session | CLI/GUI | CLI ✓ |
| S5 | save every recording with metadata | folder per recording, session.json | interrupt test | ✓ |
| S7 | export for FLOAT / GaitRite | CSV with absolute timestamps | import trial | to do |
| U1 | be set up by one research assistant | ≤ 10 min (proposed) | timed trial | to do |
| U2 | offer a calibration patients can do | seated or supported options | patient pilot | to test |
| U3 | be safe for clinical use | no exposed conductors, cleanable | safety review | to do |

## Constraints
- **C1:** cost well below the budgeted commercial goniometers ($8k + $6k).
- **C2:** works in magnetically disturbed spaces.
- **C3:** cannot be verified more precisely than its reference method (goniometer about ±5°).

## Clinical anchors (meeting 2026-11-30)
- **Smallest meaningful change:** about 5°.
- **Contracture range:** 3–25°. It starts at 0° after surgery and develops during recovery.
- **Recordings:** 5–10 min each, about 2 h per visit.
