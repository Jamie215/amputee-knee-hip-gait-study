# Session protocol and calibration

Each recording (5–10 min) follows the same opening steps. Mark each step as an **event**, live with `gaitimu record --event …` or afterwards with `gaitimu annotate`.

| Step | Event kind | What the person does | Why |
|---|---|---|---|
| 1 | `still` (~4 s) | Stand or sit completely still | Gyroscope bias |
| 2 | `reference` | Hold a comfortable still pose; the clinician measures each joint with a goniometer, e.g. `reference:ref:5:9:knee=6,hip=10` | Sets the **anatomical** zero. The joint does not need to be straight |
| 3 | `flexion_check` (optional, ~2 s) | Bend the joint a little from the reference pose | Confirms which direction is flexion |
| 4 | `calibration` (10–20 s) | Loose leg circles or figure-8s at the bars: knee bending AND the thigh moving in several directions (not a pendulum swing) | Knee axis and joint centres |
| 5 | `activity` | Walking, sit-to-stand, stairs… | The data of interest |

## Tips
- **The method needs movement.** Over long still periods (sitting, standing at the bars) the relative heading slowly drifts. Add short movement bouts, or repeat steps 1–2 between activities.
- **Calibration options for patients:** if a patient can't stand on one leg, use a seated version (swing the lower leg plus move the thigh). Check the `excitation` value in `quality.json`.
- **The reference pose must be still:** `quality.json` reports how much the joint moved during it (target < 3°).
- **Strap slipped?** Repeat steps 1–4.

## Reading `quality.json`
Each joint lists checks marked `ok` or `!!`:
- lever-arm plausibility (2–50 cm)
- axis-fit residual and calibration excitation
- agreement between two independent axis estimates
- the joint-constraint mismatch
- the fraction of time still
- reference stillness
- how confidently the flexion direction was determined

A `!!` means: repeat the calibration, or treat that joint's angles with caution.
