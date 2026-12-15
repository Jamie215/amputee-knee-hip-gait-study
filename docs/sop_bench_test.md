# SOP: first bench test of the v2 firmware (two wired boards)

**Purpose.** Check that the new (v2) firmware works on the real boards before we trust any angle from it. Firmware is the small program that runs on each sensor board. The v2 firmware was written without the boards in hand, so it is **untested on hardware** until this SOP passes.

**Who.** One person at a bench. No participant is needed until Part E, and Part E uses a team member's own leg, not a patient.

**Time.** About 45–60 minutes the first time.

**What "pass" means.** Every Part ends with a command that prints `ok` or `!!` per check, then `PASS` or `FAIL`. Write the results on the results sheet at the end.

---

## Words used here

| Word | Meaning |
|---|---|
| **Central board** | The board plugged into the PC by USB. It goes on the **thigh**. It also tells the other board when to take a reading. |
| **Peripheral board** | The board wired to the central board. It goes on the **shank** (lower leg). |
| **Tick** | One reading from both boards. There are 50 ticks per second (one every 20 ms). |
| **Matched** | Both boards' readings for the same tick reached the PC. An unmatched tick is marked invalid, never mixed up with another tick. |
| **Pairing / timing offset** | How far apart in time the two boards' readings are. The target is 3 ms or less. A large offset makes angles wrong during fast movement. |
| **Gyroscope bias** | A small false spin reading every gyroscope has. The boards measure it while held still at the start. |
| **Port** | The name the PC gives the USB connection. Windows: `COM3`, `COM4`… Mac: `/dev/cu.usbmodem…`. Linux: `/dev/ttyACM0`. |

---

## What you need

- [ ] The 2 Arduino Nano 33 BLE Rev2 boards, already wired (see `docs/hardware.md`, section 1):
  - peripheral TX (D1) → central RX (D0)
  - central TX (D1) → peripheral RX (D0)
  - GND ↔ GND
- [ ] A USB data cable (not a charge-only cable) for the central board, plus a second USB cable and a USB power bank to power the peripheral
- [ ] A PC with the Arduino IDE and Python 3.9 or newer
- [ ] A rigid ruler or flat bar, about 30–50 cm (metal or stiff wood), and strong tape or cable ties
- [ ] For Part E only: 2 elastic straps, a goniometer, and a stopwatch or the PC screen
- [ ] The results sheet (end of this document)

---

## Part A: set up the PC (once per computer)

1. **Install the Arduino IDE.** Open **Boards Manager** and install **Arduino Mbed OS Nano Boards**.
2. **Install the sensor library.** Open **Library Manager** and install **Arduino_BMI270_BMM150**.
3. **Install the analysis software.** In a terminal, inside the project folder, run:
   ```bash
   pip install -e .[dev]
   ```
4. **Check the software works:**
   ```bash
   gaitimu selftest
   ```
   **Expected:** the last line ends in `PASS`. If it says `FAIL`, stop and report it: the problem is in the software, not the boards.

---

## Part B: flash the firmware (both boards)

"Flashing" means copying the firmware onto a board. **Both boards must get v2.** The data packet between them changed, so a v1 board cannot talk to a v2 board.

1. **Flash the peripheral (shank) board first.**
   1. Plug the peripheral board into the PC by USB.
   2. In the Arduino IDE, open `firmware/legacy_dual/peripheral_imu/peripheral_imu.ino`.
   3. Choose **Tools → Board → Arduino Nano 33 BLE**. Choose the board's port under **Tools → Port**.
   4. Click **Upload**. Wait for "Done uploading".
   5. **Check:** the orange LED blinks **3 times quickly**. This means the v2 firmware started. It then blinks **slowly** (on/off about every 0.7 s). Slow blinking means "waiting for the central board". That is normal for now.
   6. Unplug it.
2. **Flash the central (thigh) board.**
   1. Plug the central board in.
   2. Open `firmware/legacy_dual/central_imu/central_imu.ino`.
   3. Choose the board and port as before, and click **Upload**.
3. **Do not change the settings** at the top of either sketch (`EMIT_D_LINE 0`, `FAST_I2C 0`) unless the troubleshooting table says to.
4. **Close the Arduino Serial Monitor** if it is open. Only one program can use the port at a time.
5. Write the date and the git version (`git log -1 --format=%h`) on the results sheet.

---

## Part C: link check (board on the desk, 1 minute)

This checks that data flows at the right rate and that the two boards stay matched.

1. Connect the link wires between the boards and plug the **central** board into the PC. The link carries data only (no power wire), so also **power the peripheral** from a second USB port or a USB power bank.
2. Lay both boards flat on the desk. **Don't touch them for the first 5 seconds** after you start the command. Both boards measure their gyroscope bias in that time.
3. Run (put in your own port name):
   ```bash
   gaitimu record --port COM3 --setup configs/setups/two_node_knee.yaml --out data/bench/link1 --duration 60 --monitor
   ```
4. **Watch the screen.** About once a second you should see a line like:
   ```
      12.0s   50 lines/s  format=G  shank valid 100.0%  pair 14.2 ms
   ```

   | On screen | Good | If not |
   |---|---|---|
   | `lines/s` | about 50 | see troubleshooting |
   | `format` | `G` | `D` means the central board still runs the old firmware: redo Part B |
   | `shank valid` | about 100 % | 0 % = the boards aren't talking (check wiring); low % = timeouts |
   | `pair` | about 13–16 ms | this is a round-trip time, **not** the timing offset |
   | `# CDIAG …` lines | `timeouts=0 wrong_seq=0 cs_fail=0` | write down the line |
   | `# PDIAG …` lines | appear about once a second | none = no messages from the peripheral |

5. **LEDs during recording:** the central LED is **on**. The peripheral LED **flickers fast** (heartbeat). A peripheral LED that stays **solid on** means its sensor stalled. Note it on the sheet.
6. When it finishes, run:
   ```bash
   gaitimu check data/bench/link1
   ```
   **Expected:** every line starts with `ok`, and the last line is `PASS`. The checks are:
   - **sample rate** 50 Hz
   - **lines lost** on the USB link: 1 % or less
   - **shank matched**: 99 % of ticks or more
   - **pairing jitter**: worst case 3 ms or less. This is the timing check from the boards' own clocks.
7. Copy the whole output onto the results sheet.

---

## Part D: ruler timing test (2 minutes)

Part C trusts the boards' own clocks. This test checks the timing **from the movement itself**, so it would catch a mistake inside the firmware too.

**Why it works.** When two sensors are fixed to one rigid object, they always spin at exactly the same speed, whichever way each is mounted. If one board's readings come late, its spin speed curve is shifted in time. `gaitimu check --ruler` measures that shift.

1. **Tape or cable-tie both boards firmly to the ruler**, about 20 cm apart. Any orientation is fine. They must not wobble.
2. Start the recording. Hold the ruler **still** for the first 5 seconds:
   ```bash
   gaitimu record --port COM3 --setup configs/setups/two_node_knee.yaml --out data/bench/ruler1 --duration 45 --monitor
   ```
3. After 5 seconds, **swing and twist the ruler vigorously** for about 30 seconds: fast back-and-forth swings, twists and flicks in different directions. Faster is better. Don't let the boards hit anything.
4. Put it down. When the recording ends, run:
   ```bash
   gaitimu check data/bench/ruler1 --ruler
   ```
   **Expected:** `ruler test: shank leads/lags thigh by X ms` with X at **3 ms or less**, and `PASS`.
   - If it says **"not enough movement"**, repeat with faster, longer swings.
   - If X is **more than 3 ms**, repeat once. If it is still above 3 ms, **stop and report it.** Angles during walking would be unreliable.

---

## Part E (optional, if C and D pass): first knee recording, end to end

This checks that a real recording goes all the way through to knee angles. Use a **team member's own leg**, not a patient. The angle values are not an accuracy test yet; that comes in a later SOP with the goniometer on several poses.

1. **Strap the boards on** (see `docs/hardware.md`, section 3):
   - central (USB) board on the **outside of the thigh**, lower third
   - peripheral on the **outside of the lower leg**, over the fibula

   Make them snug, so they don't slide. Their orientation doesn't matter.
2. Start the recording with no time limit (`Ctrl+C` stops it):
   ```bash
   gaitimu record --port COM3 --setup configs/setups/two_node_knee.yaml --out data/bench/knee1 --monitor
   ```
3. **Follow these steps and write down the start and end time of each one.** Read the times from the seconds column on screen. It shows recording time, which is what the next command needs.

   | Step | What the person does | Duration | Event name |
   |---|---|---|---|
   | 1 | Stand completely still | 5 s | `still` |
   | 2 | Stay still in a comfortable stance while a second person measures the knee with the goniometer. Write down the angle. | 5 s | `reference` |
   | 3 | Bend the knee a little, then return | 2 s | `flexion_check` |
   | 4 | Holding a support, make loose leg circles or figure-8s: bend the knee **and** move the thigh in several directions. Not just a pendulum swing. | 20 s | `calibration` |
   | 5 | Walk normally | 60 s | `activity` |

4. Press `Ctrl+C`. Then label the steps with your times, for example:
   ```bash
   gaitimu annotate data/bench/knee1 --event still:still:1:6 --event reference:ref:7:12:knee=4 --event flexion_check:flex:13:15 --event calibration:cal:17:37 --event activity:walk:40:100
   ```
   Each `--event` is written `kind:name:start:end`, in seconds. `knee=4` is the goniometer reading in degrees. Use the reading you wrote down.
5. Process it and run the bench check:
   ```bash
   gaitimu process data/bench/knee1
   ```
   ```bash
   gaitimu check data/bench/knee1
   ```
6. **What to look at:**
   - The `process` report and `data/bench/knee1/quality.json`: each check is `ok` or `!!`. Note any `!!`.
   - `data/bench/knee1/angles.csv`: during walking, the knee should bend roughly 0–60° each step. During the reference pose it should read close to your goniometer value.

---

## Troubleshooting

| What you see | Likely cause | What to do |
|---|---|---|
| `no data received` | Wrong port, or the port is busy | Check the port name. Close the Arduino Serial Monitor. Unplug and replug the board. |
| `format=D` | Central still has the old firmware | Redo Part B, step 2 |
| `shank valid 0%`; peripheral LED blinks slowly | The boards aren't talking | Check the three wires (TX→RX both ways, GND). Make sure the peripheral has power. |
| `shank valid` well below 99 %; `timeouts` above 0 in `# CDIAG` | The peripheral's reply doesn't fit in the 17 ms window | Set `#define FAST_I2C 1` in **both** sketches, reflash both, redo Part C. Write down the CDIAG line before and after. |
| `cs_fail` or `wrong_seq` above 0 | Electrical noise on the link wire | Shorten or twist the link wires, check GND. Report the numbers. |
| Peripheral LED solid on | The peripheral's sensor stalled | It retries by itself. If it keeps happening, report it. |
| Peripheral LED blinks 10 times and restarts | The sensor failed to start | Report it. Possible hardware fault. |
| `ruler test` above 3 ms | Readings not taken at the same moment | Repeat once. If it's still high, stop and report it. |
| `!!` in `quality.json` (Part E) | Weak calibration movement, or a strap slipped | Repeat Part E with bigger leg circles |

---

## What to send back

Send the filled-in results sheet. If anything failed, also send:
- the full screen output (copy and paste the terminal text)
- the `meta.json` file from the recording folder (it holds the firmware messages)

**Do not commit recordings to git.** `data/` is ignored on purpose, and recordings must never be uploaded.

---

## Results sheet

| Item | Result |
|---|---|
| Date, tester | |
| Software version (`git log -1 --format=%h`) | |
| A. `gaitimu selftest` | PASS / FAIL |
| B. Peripheral 3-blink at start-up seen | yes / no |
| C. On-screen: lines/s, format, shank valid, pair | |
| C. One `# CDIAG` line (copy) | |
| C. `gaitimu check data/bench/link1` | PASS / FAIL; paste output |
| D. `gaitimu check data/bench/ruler1 --ruler` | offset ___ ms; PASS / FAIL |
| E. `quality.json` `!!` items | |
| E. Knee angle at reference vs goniometer | ___° vs ___° |
| E. Knee range during walking | ___° to ___° |
| `FAST_I2C` used? | 0 / 1 |
| Notes | |
