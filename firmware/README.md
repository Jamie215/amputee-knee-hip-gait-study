# Firmware

## `legacy_dual/`: the existing two-board hardware (v2)
Ported from DualIMU_Goniometer, with two changes:
1. **Raw gyroscope** (bias-corrected, rad/s) streamed for both boards (`G` line). The new angle method needs it.
2. **Token-synchronised sampling:** each 20 ms tick, the central sends `'T', seq`. Both boards sample at once, and the samples are paired by sequence number. This removes the up-to-20 ms misalignment of v1.

Everything else is unchanged: collect-on-demand, BMI270 handedness fix, Mahony filter, fault guards, watchdogs, LED codes, `# CDIAG` / `# PDIAG` diagnostics.

> **Not yet tested on hardware.** It was written in a cloud session without the boards. Please flash and check it as below before relying on it.

### Flash
1. Arduino IDE, board **Arduino Nano 33 BLE**, library **Arduino_BMI270_BMM150**.
2. Flash `legacy_dual/central_imu/central_imu.ino` to the thigh (USB) board and `legacy_dual/peripheral_imu/peripheral_imu.ino` to the shank board. **Both boards must run v2**, because the peripheral packet changed.

### Check
```bash
gaitimu record --port <port> --setup configs/setups/two_node_knee.yaml --out data/check --duration 60 --monitor
```
What to look for:
- **lines/s ≈ 50**
- **format = G**
- **shank valid ≈ 100 %**
- **pair ≈ 13–16 ms**
- in `# CDIAG`: `timeouts=0`, `wrong_seq=0`, `cs_fail=0`
- in `# PDIAG`: `reply_avg_us` about 13 000–16 000

**If `timeouts` is non-zero,** the read + reply doesn't fit the 17 ms window. Try `#define FAST_I2C 1` in both sketches (400 kHz IMU bus), and report the CDIAG numbers.

Then run `gaitimu check data/check`. It prints `ok` or `!!` for the sample rate, lost lines, matched ticks and pairing jitter, then PASS or FAIL.

**Alignment test:** tape both boards to one rigid ruler, swing it fast, then run `gaitimu check <recording> --ruler`. It measures the time offset between the boards from the movement itself (target ≤ 3 ms).

The full step-by-step procedure, with a results sheet: `docs/sop_bench_test.md`.

**Old GUI:** set `EMIT_D_LINE 1` in the central so `knee_gui.py` from the old repo still works (no gyro then).

## Future: `hub/`
A single MCU with an I²C multiplexer and plug-in sensor ports. See `docs/hardware.md` and `docs/protocol.md`; the frame format is already implemented in `gaitimu.io.protocol`.
