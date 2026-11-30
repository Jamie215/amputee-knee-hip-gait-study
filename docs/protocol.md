# Data formats

## Existing boards: central → PC text lines (115200 baud, 50 Hz)

### v2 `G` line (firmware/legacy_dual, default): `G` + 24 fields
```
G,seq,t_thigh_us,tw,tx,ty,tz,tax,tay,taz,tgx,tgy,tgz,t_shank_us,sw,sx,sy,sz,sax,say,saz,sgx,sgy,sgz,pair_us
```
| Field | Meaning |
|---|---|
| `seq` | tick number (uint16, wraps) |
| `t_thigh_us` | central `micros()` at the middle of its IMU read |
| `tw..tz` | thigh on-board Mahony quaternion (w, x, y, z) |
| `tax..taz` | thigh accelerometer, **g**, right-handed |
| `tgx..tgz` | thigh gyroscope, **rad/s**, bias-corrected |
| `t_shank_us` | **peripheral's own** `micros()` at the middle of its read; 0 = no valid matched sample |
| `s*` | shank quaternion / accel / gyro (all 0 when unmatched or rejected) |
| `pair_us` | time from token sent to matching reply parsed (central clock); 0 = timed out |

### v1 / `EMIT_D_LINE=1` `D` line: `D` + 17 fields
```
D,t_thigh_us,tw,tx,ty,tz,tax,tay,taz,t_shank_recv_us,sw,sx,sy,sz,sax,say,saz,age_us
```
No gyro, so only the legacy method can process it.

Lines starting with `#` are firmware messages and diagnostics (`# CDIAG`, `# PDIAG`), saved alongside the data.

## Existing boards: central ↔ peripheral (UART 115200)
| Direction | Bytes | Meaning |
|---|---|---|
| C → P | `'S'` | keepalive / start (peripheral calibrates gyro bias, ~3 s) |
| C → P | `'X'` | idle |
| C → P | `'T', seq` | sync token: sample now and reply with this sequence byte |
| P → C | 48-byte frame | `0xAC, seq, t_us(u32), q[4](f32), acc[3](f32, g), gyr[3](f32, rad/s), status, XOR` |
| P → C | PDiag frame | `0xAB, PDiag struct, XOR` (once a second, unchanged from v1) |

### Timing per 20 ms tick
1. The central sends the token and reads its IMU (about 8–11 ms).
2. The peripheral reads its IMU (about 8–11 ms) and replies (48 B ≈ 4.2 ms).
3. The central waits up to 17 ms for the matching sequence number, then writes one line.

A missing reply means the shank side is marked invalid for that tick, never paired with the wrong sample.

## Future hub: binary frames (`io/protocol.py`)
| Offset | Size | Field |
|---|---|---|
| 0 | 2 | sync `A5 5A` |
| 2 | 1 | version (1) |
| 3 | 2 | seq (uint16) |
| 5 | 4 | hub_time_us (uint32) |
| 9 | 1 | port_mask (bit p = sensor on port p) |
| 10 | 13 × n | per port: ax, ay, az (int16, 2048 LSB/g), gx, gy, gz (int16, 16.4 LSB/(°/s)), status (u8) |
| end | 2 | CRC-16/CCITT-FALSE over bytes [2, end) |

## Stored recordings (`io/storage.py`)
```
<session>/session.json
<session>/<recording>/meta.json   setup, fs, events (incl. goniometer values), firmware notes
<session>/<recording>/imu.csv     t, seq, <segment>_ax..az (m/s²), _gx..gz (rad/s), _qw..qz, _valid, _tlocal (s)
```
