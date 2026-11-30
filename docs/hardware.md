# Hardware

## 1. Existing setup (step 1): two wired boards
| Part | Details |
|---|---|
| Boards | 2 × Arduino Nano 33 BLE Rev2, onboard BMI270 (accel + gyro); the BMM150 magnetometer is unused |
| Central (thigh) | USB to the PC; samples its own IMU and asks the peripheral to sample |
| Peripheral (shank) | wired UART to the central (115200 baud, both directions + GND) |
| Rate | 50 Hz paired samples |
| Firmware | `firmware/legacy_dual` (v2): raw gyro + token-synchronised sampling |
| Placement (meeting 2026-11-30) | lateral femur; laterally over the fibula |

Wiring (unchanged from the old prototype):
```
Peripheral TX (D1) -> Central RX (D0)     shank data
Central TX (D1)    -> Peripheral RX (D0)  keepalive + sync tokens
GND <-> GND
```

## 2. Planned: plug-and-play star hub (2 to 8 nodes)
Recommended topology for "add a node to measure another joint":

```
                 ┌──────── hub (one MCU, worn at the belt/pelvis) ────────┐
 PC <── USB ──── │  MCU ── I²C ── TCA9548A multiplexer (8 ports)          │
 (later: one     │                 │ port0 │ port1 │ port2 │ ...          │
  wireless link) └─────────────────┼───────┼───────┼──────────────────────┘
                                   │       │       │   4-wire cable + magnetic connector
                                 [IMU]   [IMU]   [IMU]  (VCC, GND, SDA, SCL)
                                 pelvis  thigh   shank   passive nodes: IMU breakout only
```

- **Plug-and-play:** when a recording starts, the hub scans its ports and reports which ones have a sensor. The setup file maps port → segment.
- **One clock:** all nodes are sampled by the same MCU, so there is no time-synchronisation problem. The joint-constraint filter needs ≤ 10 ms alignment.
- **Nodes:** cheap, small and light, with no MCU or battery per node.
- **Wireless later:** only the hub needs a radio, so there is one link instead of one per node (avoiding the BLE connection-count limit).
- **Data format:** binary frames, `io/protocol.py` (already implemented and tested in software).
- **Risk:** I²C over about 1 m of cable. Mitigation: 100–400 kHz bus speed, short twisted cable, or a differential I²C extender (e.g. PCA9615) if needed.
- **Alternative considered:** one MCU per node on an RS-485/CAN daisy chain. Longer cables, but heavier nodes plus addressing and clock-sync work.

## 3. Mounting
- **Orientation and exact position are free.** The software learns the axis and the joint centre from movement.
- **What matters:**
  - **rigid attachment**, avoiding muscle bellies
  - **no slipping** during a recording (recalibrate if a strap moves)
  - a **labelled sensor ↔ segment assignment**
  - the **same spot every session** (for reversibility comparisons)
- **Suggested sites:**
  - sacrum (pelvis)
  - lateral lower third of the thigh
  - flat inner-front tibia, or lateral over the fibula as decided
  - rigid lateral wall of the socket
  - pylon clamp
- **A socket-mounted sensor measures the socket, not the bone.** Record the socket alignment angles from the prosthetist.
