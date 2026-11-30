"""Binary frame format for the FUTURE N-port hub (see docs/protocol.md).

The existing two-board hardware uses text lines instead (sources/legacy_dual_source.py).
This module fixes the contract early so firmware and software can be built against it.

Frame (little-endian):
    0   2   sync          0xA5 0x5A
    2   1   version       1
    3   2   seq           uint16, +1 per frame (wraps)
    5   4   hub_time_us   uint32, hub micros() at the sample instant
    9   1   port_mask     bit p set = a sensor is present on port p (p = 0..7)
   10  13n  per present port, in port order:
                ax, ay, az   int16   accelerometer, LSB = 1/ACC_LSB_PER_G g
                gx, gy, gz   int16   gyroscope,     LSB = 1/GYR_LSB_PER_DPS deg/s
                status       uint8   1 = good sample
  end   2   crc16         CRC-16/CCITT-FALSE over bytes [2, end)
"""
from __future__ import annotations

import struct
from dataclasses import dataclass, field
from typing import Dict, Iterator, List, Tuple

import numpy as np

SYNC = b"\xA5\x5A"
VERSION = 1
MAX_PORTS = 8
ACC_LSB_PER_G = 2048.0      # +-16 g full scale
GYR_LSB_PER_DPS = 16.4      # +-2000 deg/s full scale
_HDR = struct.Struct("<BHIB")           # version, seq, hub_time_us, port_mask
_PORT = struct.Struct("<6hB")


def crc16_ccitt(data: bytes, crc: int = 0xFFFF) -> int:
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else (crc << 1)
            crc &= 0xFFFF
    return crc


@dataclass
class PortSample:
    acc_g: np.ndarray        # (3,)
    gyr_dps: np.ndarray      # (3,)
    status: int = 1


@dataclass
class Frame:
    seq: int
    hub_time_us: int
    ports: Dict[int, PortSample] = field(default_factory=dict)


def encode_frame(frame: Frame) -> bytes:
    mask = 0
    body = b""
    for p in sorted(frame.ports):
        if not 0 <= p < MAX_PORTS:
            raise ValueError(f"port {p} out of range")
        mask |= 1 << p
        s = frame.ports[p]
        a = np.clip(np.round(np.asarray(s.acc_g) * ACC_LSB_PER_G), -32768, 32767).astype(int)
        g = np.clip(np.round(np.asarray(s.gyr_dps) * GYR_LSB_PER_DPS), -32768, 32767).astype(int)
        body += _PORT.pack(*a, *g, s.status)
    payload = _HDR.pack(VERSION, frame.seq & 0xFFFF, frame.hub_time_us & 0xFFFFFFFF, mask) + body
    return SYNC + payload + struct.pack("<H", crc16_ccitt(payload))


def frame_length(port_mask: int) -> int:
    return len(SYNC) + _HDR.size + _PORT.size * bin(port_mask).count("1") + 2


class FrameDecoder:
    """Streaming decoder: feed() arbitrary byte chunks, get complete, CRC-checked frames.

    A corrupted frame is dropped and the decoder resynchronises on the next sync word,
    so a lost or extra byte costs one frame, never a lasting desync.
    """

    def __init__(self):
        self.buf = bytearray()
        self.crc_errors = 0
        self.bad_version = 0

    def feed(self, data: bytes) -> List[Frame]:
        self.buf.extend(data)
        out: List[Frame] = []
        while True:
            i = self.buf.find(SYNC)
            if i < 0:
                del self.buf[:-1]  # keep a possible first sync byte
                return out
            del self.buf[:i]
            if len(self.buf) < len(SYNC) + _HDR.size:
                return out
            version, seq, t_us, mask = _HDR.unpack_from(self.buf, len(SYNC))
            if version != VERSION:
                self.bad_version += 1
                del self.buf[:1]
                continue
            n = frame_length(mask)
            if len(self.buf) < n:
                return out
            payload = bytes(self.buf[len(SYNC):n - 2])
            (crc,) = struct.unpack_from("<H", self.buf, n - 2)
            if crc != crc16_ccitt(payload):
                self.crc_errors += 1
                del self.buf[:1]
                continue
            ports: Dict[int, PortSample] = {}
            off = _HDR.size
            for p in range(MAX_PORTS):
                if mask & (1 << p):
                    vals = _PORT.unpack_from(payload, off)
                    off += _PORT.size
                    ports[p] = PortSample(np.array(vals[0:3]) / ACC_LSB_PER_G,
                                          np.array(vals[3:6]) / GYR_LSB_PER_DPS, vals[6])
            out.append(Frame(seq, t_us, ports))
            del self.buf[:n]


def seq_gaps(seqs: List[int], modulo: int = 1 << 16) -> List[Tuple[int, int]]:
    """(index, n_missing) for every jump in a wrapping sequence counter."""
    gaps = []
    for i in range(1, len(seqs)):
        d = (seqs[i] - seqs[i - 1]) % modulo
        if d != 1:
            gaps.append((i, (d - 1) % modulo))
    return gaps


def iter_frames(data: bytes) -> Iterator[Frame]:
    yield from FrameDecoder().feed(data)
