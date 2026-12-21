"""Tests for serial framing (CRC-16, COBS, frame reader).

The first three groups test Ben's algorithms; the last two test the helpers
built on them. Until crc16_ccitt / cobs_encode / cobs_decode are implemented,
everything here fails with NotImplementedError: that's expected.
"""

import binascii
import random

import pytest

from hil_sim.io.framing import (
    FrameReader,
    cobs_decode,
    cobs_encode,
    crc16_ccitt,
    decode_frame,
    encode_frame,
)

# ---------------------------------------------------------------- CRC-16


def test_crc_check_value():
    # The standard "check" value every CRC catalogue lists for this variant.
    assert crc16_ccitt(b"123456789") == 0x29B1


def test_crc_empty_is_init():
    assert crc16_ccitt(b"") == 0xFFFF


def test_crc_matches_python_stdlib_on_random_data():
    # binascii.crc_hqx implements the same polynomial; an independent reference.
    rng = random.Random(1)
    for n in (1, 2, 7, 20, 64, 255):
        data = bytes(rng.randrange(256) for _ in range(n))
        assert crc16_ccitt(data) == binascii.crc_hqx(data, 0xFFFF)


def test_crc_catches_a_single_flipped_bit():
    data = bytearray(b"speed=500.0 current=2.05")
    good = crc16_ccitt(bytes(data))
    data[5] ^= 0x04
    assert crc16_ccitt(bytes(data)) != good


# ---------------------------------------------------------------- COBS encode

# (decoded, encoded) pairs, encoded WITHOUT the trailing 0x00 delimiter.
COBS_VECTORS = [
    (b"", b"\x01"),
    (b"\x00", b"\x01\x01"),
    (b"\x00\x00", b"\x01\x01\x01"),
    (b"\x00\x11\x00", b"\x01\x02\x11\x01"),
    (b"\x11\x22\x00\x33", b"\x03\x11\x22\x02\x33"),
    (b"\x11\x22\x33\x44", b"\x05\x11\x22\x33\x44"),
    (b"\x11\x00\x00\x00", b"\x02\x11\x01\x01\x01"),
]


@pytest.mark.parametrize(("decoded", "encoded"), COBS_VECTORS)
def test_cobs_encode_known_vectors(decoded, encoded):
    assert cobs_encode(decoded) == encoded


@pytest.mark.parametrize("n", [0, 1, 100, 253, 254, 255, 256, 508, 509, 600])
def test_cobs_encode_has_no_zeros_and_bounded_overhead(n):
    data = bytes(range(1, 256)) * 3
    data = data[:n]
    enc = cobs_encode(data)
    assert 0 not in enc
    assert len(enc) <= n + n // 254 + 1


# ---------------------------------------------------------------- COBS decode


@pytest.mark.parametrize(("decoded", "encoded"), COBS_VECTORS)
def test_cobs_decode_known_vectors(decoded, encoded):
    assert cobs_decode(encoded) == decoded


def test_cobs_decode_254_byte_block_has_no_implied_zero():
    run = bytes(range(1, 255))  # 254 non-zero bytes
    assert cobs_decode(b"\xff" + run) == run


def test_cobs_round_trip_random_data():
    rng = random.Random(2)
    for _ in range(300):
        n = rng.choice([0, 1, 2, 5, 20, 253, 254, 255, 256, 300])
        # mix of zero-heavy and zero-free data
        p_zero = rng.choice([0.0, 0.1, 0.5])
        data = bytes(0 if rng.random() < p_zero else rng.randrange(1, 256) for _ in range(n))
        assert cobs_decode(cobs_encode(data)) == data


@pytest.mark.parametrize(
    "bad",
    [
        b"\x00",  # a zero can never appear inside COBS data
        b"\x05\x11\x22",  # code says 4 data bytes follow, only 2 do
        b"\x03\x11\x00",  # zero inside a block
    ],
)
def test_cobs_decode_rejects_malformed(bad):
    assert cobs_decode(bad) is None


# ---------------------------------------------------------------- frames


def test_frame_round_trip_and_ends_with_single_delimiter():
    payload = b"\x01\x00\x00\x00hello\x00world"
    wire = encode_frame(payload)
    assert wire[-1] == 0
    assert 0 not in wire[:-1]
    assert decode_frame(wire[:-1]) == payload


def test_frame_with_corrupted_byte_is_rejected():
    wire = bytearray(encode_frame(b"\x10\x20\x30\x40\x50"))
    wire[3] ^= 0x01
    assert decode_frame(bytes(wire[:-1])) is None


# ---------------------------------------------------------------- stream reader


def test_reader_handles_frames_split_and_joined_arbitrarily():
    payloads = [bytes([i]) * (i + 1) + b"\x00" for i in range(10)]
    stream = b"".join(encode_frame(p) for p in payloads)
    rng = random.Random(3)
    reader = FrameReader()
    got, i = [], 0
    while i < len(stream):
        n = rng.randint(1, 15)  # serial reads return arbitrary chunk sizes
        got += reader.feed(stream[i : i + n])
        i += n
    assert got == payloads
    assert reader.good_frames == 10 and reader.bad_frames == 0


def test_reader_resyncs_after_boot_garbage():
    # Like the ESP32 printing its boot log before our firmware starts talking.
    garbage = b"ets Jun  8 2016 00:22:57\r\nrst:0x1 (POWERON_RESET)\r\n"
    reader = FrameReader()
    got = reader.feed(garbage + encode_frame(b"first") + encode_frame(b"second"))
    # The garbage has no 0x00 of its own, so it becomes the front of the first
    # frame: that frame fails its CRC and is dropped. Everything after is clean.
    assert got == [b"second"]
    assert reader.bad_frames == 1


def test_reader_drops_corrupted_frame_and_keeps_the_next():
    good1, good2 = encode_frame(b"aaaa"), encode_frame(b"bbbb")
    bad = bytearray(encode_frame(b"cccc"))
    bad[2] ^= 0xFF
    reader = FrameReader()
    assert reader.feed(good1 + bytes(bad) + good2) == [b"aaaa", b"bbbb"]
    assert reader.bad_frames == 1


def test_reader_discards_runaway_frame():
    reader = FrameReader(max_frame_len=32)
    got = reader.feed(b"\x7f" * 1000 + b"\x00" + encode_frame(b"ok"))
    assert got == [b"ok"]
    assert reader.bad_frames == 1
