---
name: algorithm-change
description: Change or add any processing algorithm in gaitimu (calibration, gyro bias, hinge axis, lever arms, anatomical zero, the Weygers relative filter, tilt, joint angles, time alignment, gap handling) and prove it with a simulator ground-truth test. Use for any change under src/gaitimu/ that can move an angle.
---

# Change an algorithm, with a ground-truth test

The simulator (`src/gaitimu/sources/simulator.py`) invents a leg moving in a
known way and makes the sensor data that movement would give. It returns
`(rec, truth)`: `rec` is the fake recording, `truth` is the answer key. Every
algorithm change needs a test that compares our output with `truth`
(CLAUDE.md, Conventions).

## 1. Write the test first

Follow the existing tests: `tests/test_pipeline.py` (whole pipeline) and
`tests/test_calibration.py` (one stage). Fixtures are in `tests/conftest.py`
(`knee_setup`, `hip_knee_setup`, `knee_sim`, `hip_knee_sim`).

```python
@pytest.mark.parametrize("seed", [11, 12, 13])          # several virtual patients
def test_knee_angle_with_short_calibration(knee_setup, seed):
    rec, truth = simulate(knee_setup, Protocol(calib_s=10, walk_s=20), SimConfig(fs=50, seed=seed))
    res = process(rec, knee_setup)
    m = rec.t > 5                                        # skip the opening still period
    err = res.angles["knee_flex_deg"].to_numpy() - truth.joint_angles_deg["knee"]["flex"]
    assert np.sqrt(np.mean(err[m] ** 2)) < 2.5
```

- **Make the hard case.** Set the `Protocol` / `SimConfig` knob the change is
  about: `calib_s`, `body_roll_deg`, `sample_offset_s`, `gonio_error_deg`,
  `gyro_bias`, `fs`, `random_mounting`, and so on.
- **Compare with the right part of `truth`:** `joint_angles_deg[joint][flex|abd|rot]`,
  `hinge_axes`, `lever_arms`, `gyro_bias`, `pelvis_tilt_deg`.
- **Choose limits with a clinical reason.** About 5° is the smallest
  meaningful change. Keep angle limits well under it (existing tests use
  2–3° RMSE). Lever arms are in metres (existing: 2–3 cm). Write the reason
  in a comment.
- **Use more than one seed.** One lucky case is not proof.
- If the simulator can't produce the condition (for example stairs or
  sit-to-stand), say so. Extend the simulator first, with its own test in
  `tests/test_simulator.py`. Don't claim a pass.

## 2. Check that the test catches the problem

Run the new test on the **old** code (`git stash` the change). It should fail
or show a bigger error. If it already passes, it isn't testing the change.

## 3. Make the change and run everything

```bash
pytest
gaitimu selftest
```

## 4. Report

- Error before vs after, in degrees (or cm), per seed or as a range.
- Whether any other test's error got worse.
- Anything the simulator does not model that could matter on real patients
  (soft-tissue movement, strap slip, prosthetic parts).

Keep SI units inside the code and degrees only in outputs. If the change
reverses a decision in `docs/decisions.md`, stop and ask first.
