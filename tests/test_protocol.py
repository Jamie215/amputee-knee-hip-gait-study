import numpy as np

from gaitimu.io.protocol import Frame, FrameDecoder, PortSample, encode_frame, seq_gaps
from gaitimu.model.setup import Segment, Joint, Setup
from gaitimu.sources.serial_source import bytes_to_recording


def _frame(seq, ports=(0, 1, 3)):
    return Frame(seq, 1000 * seq, {p: PortSample(np.array([0.1 * p, 0, 1.0]), np.array([10.0, -5, p]), 1)
                                   for p in ports})


def test_roundtrip():
    f = _frame(7)
    out = FrameDecoder().feed(encode_frame(f))
    assert len(out) == 1 and out[0].seq == 7 and set(out[0].ports) == {0, 1, 3}
    for p in (0, 1, 3):
        assert np.allclose(out[0].ports[p].acc_g, f.ports[p].acc_g, atol=1e-3)
        assert np.allclose(out[0].ports[p].gyr_dps, f.ports[p].gyr_dps, atol=0.1)


def test_corruption_and_resync():
    good = [encode_frame(_frame(i)) for i in range(5)]
    bad = bytearray(good[2])
    bad[12] ^= 0xFF
    stream = b"\x00\x13garbage" + good[0] + good[1] + bytes(bad) + good[3] + good[4]
    dec = FrameDecoder()
    frames = []
    for i in range(0, len(stream), 7):  # arbitrary chunking
        frames += dec.feed(stream[i:i + 7])
    assert [f.seq for f in frames] == [0, 1, 3, 4]
    assert dec.crc_errors >= 1
    assert seq_gaps([f.seq for f in frames]) == [(2, 1)]


def test_seq_wraparound():
    assert seq_gaps([65534, 65535, 0, 1]) == []


def test_hub_bytes_to_recording():
    setup = Setup("hub", [Segment("thigh", 0), Segment("shank", 1)], [Joint("knee", "thigh", "shank")],
                  hardware="hub", sample_rate_hz=100)
    data = b"".join(encode_frame(_frame(i, (0, 1))) for i in range(10))
    rec = bytes_to_recording([data], setup)
    assert len(rec) == 10 and set(rec.nodes) == {"thigh", "shank"}
    assert np.allclose(rec.nodes["thigh"].acc[:, 2], 9.80665, atol=0.01)
