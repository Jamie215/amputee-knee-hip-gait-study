# Design decisions

Each decision records **what** was decided and **why**. Reverse one only after discussing it.

## D1. No magnetometer
- **What:** joint angles use the accelerometer and gyroscope only.
- **Why:**
  - A magnetometer only adds heading (which way a sensor faces). Indoors it is distorted by steel: beds, wheelchairs, parallel bars, cars, building frames. Two sensors can even see different "norths".
  - Joint-constraint methods recover the *relative* heading between segments without it. In Kok et al. 2026: Weygers (no magnetometer) 4.1° vs VQF + magnetometer + IK 3.8°, in only mildly disturbed conditions.
  - A magnetometer cannot provide an anatomical zero either.

## D2. Rotation between segments, not each segment against gravity
- **What:** angle = relative orientation of the two sensors (Weygers 2020 filter), projected onto the joint axis.
- **Why:** the old method subtracted two gravity tilts. That assumes the knee bends in a vertical plane, so it under-reads in turns and pivots and reads about 0° when bending while lying on the side (shown in `tests/test_pipeline.py`). It also cannot measure the hip, because pelvic tilt hides hip contracture. Relative rotation has none of these problems.
- **Cost:** needs raw gyroscope data and some movement. In long still periods the relative heading coasts on the gyros.

## D3. Anatomical zero from the clinician's goniometer
- **What:** 0° and the scale come from a goniometer reading in a still reference pose, entered as a `reference` event.
- **Why:**
  - Sensors measure the boards, not the bones, so no algorithm knows where "anatomically straight" is.
  - Patients with contractures cannot straighten the joint, so the "zero at the start pose" method would hide the contracture.
  - The goniometer test is already standard clinical practice.
- **Limit:** static accuracy cannot beat the goniometer (about ±5°).

## D4. N-node, setup-file driven software
- **What:** segments and joints come from YAML. Hinge (knee) and ball (hip) joint types.
- **Why:** the study needs 2 to 5 sensors depending on amputation level. Adding a joint should be a configuration change.

## D5. Triggered, sequence-matched sampling (existing boards)
- **What:** each tick, the central sends a token with a sequence number; both boards sample; the central pairs them by that number.
- **Why:** before, the central paired its sample with the newest shank packet, up to about 20 ms older. At knee speeds of about 350 °/s that is 3.5–7° of error, at or above the clinical threshold, and it breaks the joint constraint.
- **Remaining offset:** sensor data age, about ±5 ms at the default 100 Hz sensor rate. It is logged and checked.

## D6. Existing hardware first, star hub next
- **What:** step 1 runs on the two wired Nano boards (v2 firmware). The planned next hardware is one hub MCU with an I²C multiplexer and passive sensor nodes on magnetic connectors.
- **Why:** the team wanted the new software working on the boards it already has. The hub gives plug-and-play with one clock (no sync problem) and only one wireless link later.
- **Details:** `hardware.md`.

## D7. Own implementation of the Weygers filter
- **What:** written in-house from the paper, about 150 lines, with forward + backward passes blended by uncertainty.
- **Why:** transparent and testable, and useful for learning. It avoids depending on a little-known package; `dfjimu` could later be added as a cross-check.
