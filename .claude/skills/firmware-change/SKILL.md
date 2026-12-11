---
name: firmware-change
description: Change the Arduino firmware in firmware/legacy_dual (central or peripheral sketch) or the serial/UART data format between boards and PC. Use for any edit to a .ino file, the G/D line format, the sync token or the 48-byte peripheral frame.
---

# Change the firmware or the data format

Firmware can't be compiled, flashed or bench-tested from a cloud session. Say
so clearly, and give the user the steps to do it.

## 1. Find every place the format lives

The format is a contract between the boards and the Python code. Change all of
these together, in one commit:
- `firmware/legacy_dual/central_imu/central_imu.ino` and
  `firmware/legacy_dual/peripheral_imu/peripheral_imu.ino`
- `docs/protocol.md` (the field tables)
- `src/gaitimu/io/protocol.py` (parsing) and `src/gaitimu/sources/legacy_dual_source.py`
- tests: `tests/test_protocol.py`, `tests/test_legacy_source.py`

Search for the old field name or byte count to make sure nothing is missed.

## 2. Keep these

- **The BMI270 x-axis flip must stay.** The Arduino library returns a
  reflected (left-handed) frame.
- Triggered, sequence-matched sampling (token → both boards sample → match by
  `seq`). Don't go back to free-running boards.
- No magnetometer (`docs/decisions.md`).
- Old recordings must still load. If the format changes, add a new line type
  or version rather than changing the meaning of an existing field.

## 3. Test what can be tested here

```bash
pytest
gaitimu selftest
```

Add a parser test with a sample line or frame in the new format.

## 4. Tell the user how to flash and check

Start from the "Flash" and "Check" sections of `firmware/README.md` and update
them if the change affects them. Then tell the user, in plain steps:
1. Which boards need reflashing (central, peripheral, or both). Both must run
   matching versions.
2. How to flash (board, library, which sketch goes on which board).
3. The bench check (`gaitimu record ... --monitor`) and what "good" looks
   like for this change: for example `pair_us` not 0 and no gaps in `seq`.
4. What to send back if it doesn't work (the `# CDIAG` / `# PDIAG` lines).

In the summary and PR, write **"untested on hardware"** unless the user has
confirmed a bench test.
