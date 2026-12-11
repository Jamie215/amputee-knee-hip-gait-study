# Firmware (Arduino sketches for the existing two-board setup)

Read with the root CLAUDE.md. These rules apply to everything under `firmware/`.

- `legacy_dual/central_imu/`: the central board. It sends the sync token,
  reads its own IMU and writes one text line per tick to the PC.
- `legacy_dual/peripheral_imu/`: the peripheral board. It samples on the token
  and replies with a 48-byte frame.
- How to flash and check the boards: `firmware/README.md`.
- The line and frame formats are in `docs/protocol.md`. The Python parser is
  `src/gaitimu/io/protocol.py`. Change all three together (see the
  `firmware-change` skill).

## Rules

- **The BMI270 x-axis flip must stay.** The Arduino library returns a
  reflected (left-handed) frame. Removing the flip makes every angle wrong.
- Keep triggered, sequence-matched sampling: the central sends a token, both
  boards sample, and the pair is matched by sequence number.
- No magnetometer (`docs/decisions.md`).
- Old recordings must still load. Add a new line type or version rather than
  changing what an existing field means.
- **Firmware cannot be compiled, flashed or bench-tested from a cloud
  session.** Say so, give the user flashing and bench-check steps, and write
  "untested on hardware" until they confirm a test.
