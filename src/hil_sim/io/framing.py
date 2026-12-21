"""Framing: turning a serial byte stream back into whole messages.

UDP delivers whole packets. A serial port (USB cable to the ESP32) delivers a
plain stream of bytes: no message boundaries, and bytes can be lost or garbled
(e.g. the ESP32 prints boot text when it resets). Framing fixes that:

    payload --(append CRC-16)--> payload+crc --(COBS encode)--> body --(append 0x00)--> wire

1. CRC-16 (2 bytes) is a checksum of the payload. The receiver recomputes it;
   if it doesn't match, the frame was corrupted and is dropped, never acted on.
2. COBS (Consistent Overhead Byte Stuffing) rewrites the bytes so that 0x00
   never appears inside them. That frees 0x00 to mean "end of frame".
3. Receiver: collect bytes until 0x00, COBS-decode, check the CRC. After any
   garbage it simply waits for the next 0x00 and is back in sync.

Overhead: 1 COBS byte (+1 per 254 bytes) + 2 CRC bytes + 1 delimiter.
"""

from __future__ import annotations

import struct

DELIMITER = 0x00
CRC = struct.Struct("<H")  # CRC-16 stored little-endian after the payload


def crc16_ccitt(data: bytes, init: int = 0xFFFF) -> int:
    """CRC-16/CCITT-FALSE of `data`. Check value: crc16_ccitt(b"123456789") == 0x29B1.

    Parameters: polynomial 0x1021, initial value 0xFFFF, no bit reflection,
    no final XOR. Bitwise algorithm (fine for ~20-byte frames):

        crc = init
        for each byte b:
            crc ^= b << 8                 # bring the byte into the top 8 bits
            repeat 8 times:
                if the top bit (0x8000) of crc is set:
                    crc = (crc << 1) ^ 0x1021
                else:
                    crc = crc << 1
                crc &= 0xFFFF             # Python ints don't overflow; C's uint16_t does
        return crc
    """
    crc = init
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = (crc << 1) ^ 0x1021
            else:
                crc <<= 1
            crc &= 0xFFFF
    return crc


def cobs_encode(data: bytes) -> bytes:
    """COBS-encode `data`. The result contains no 0x00 bytes (delimiter NOT appended).

    Idea: split the data at each zero byte. Each piece becomes one block:
    a "code" byte = (length of the piece + 1), then the piece's non-zero bytes.
    The zero itself is not written; the code byte implies it.

        11 22 00 33   ->   03 11 22 | 02 33
        00            ->   01 | 01
        (empty)       ->   01

    A block holds at most 254 data bytes (code 0xFF). Code 0xFF means
    "254 bytes, and NO zero follows": a run of non-zero bytes longer than 254
    is split into several blocks with no zeros between them.

    One way to write it:
        out = bytearray([0])     # placeholder for the first code byte
        code_index = 0           # where the current block's code byte lives
        code = 1                 # (bytes in current block) + 1
        for each byte b:
            if b == 0:
                close the block: out[code_index] = code; start a new block
                (new placeholder appended, code_index moves to it, code = 1)
            else:
                append b, code += 1
                if code == 0xFF: close the block and start a new one (as above)
        finally close the last block: out[code_index] = code
    """
    # TODO(Ben): implement
    out = bytearray([0])
    code_index = 0 #current idx of the looked at code byte
    code = 1 #bytes in current block + 1
    for b in data:
        if b == 0:
            out[code_index] = code
            out.append(0) #placeholder for the next code byte
            code_index = len(out) - 1
            code = 1
        else:
            out.append(b)
            code += 1
            if code == 0xFF: #if we are maxed out, close block and restart
                out[code_index] = code
                out.append(0) #placeholder for the next code byte
                code_index = len(out) - 1
                code = 1
    out[code_index] = code
    return bytes(out)

def cobs_decode(data: bytes) -> bytes | None:
    """Undo cobs_encode. `data` excludes the 0x00 delimiter. Returns None if malformed.

    Walk the blocks:
        i = 0
        while i < len(data):
            code = data[i]
            code 0 is impossible in valid COBS -> return None
            the next (code - 1) bytes are data: copy them
                (if fewer than code - 1 bytes are left, or any of them is 0 -> None)
            move i past the block
            if code < 0xFF and this was NOT the last block: append a 0x00
        return the bytes

    Returning None (instead of raising) matters: garbage on the wire is normal,
    not exceptional, and the receiver just counts it and moves on.
    """
    out = bytearray()
    i = 0
    while i < len(data):
        code = data[i]
        if code == 0:
            return None
        if i + code > len(data) + 1: #not enough bytes left for this block
            return None
        if 0 in data[i + 1:i + code]: #a zero appeared inside the block
            return None
        out.extend(data[i + 1:i + code]) #copy bytes down
        i += code
        if code < 0xFF and i < len(data): #if not last block, append a zero
            out.append(0)
    return bytes(out)


def encode_frame(payload: bytes) -> bytes:
    """payload -> bytes ready for the wire (CRC appended, COBS-encoded, 0x00 at the end)."""
    body = payload + CRC.pack(crc16_ccitt(payload))
    return cobs_encode(body) + bytes([DELIMITER])


def decode_frame(frame: bytes) -> bytes | None:
    """One frame (without the 0x00 delimiter) -> payload, or None if malformed or bad CRC."""
    body = cobs_decode(frame)
    if body is None or len(body) < CRC.size:
        return None
    payload, (crc,) = body[: -CRC.size], CRC.unpack(body[-CRC.size :])
    if crc16_ccitt(payload) != crc:
        return None
    return payload


class FrameReader:
    """Turns arbitrary chunks of received bytes into complete, checked payloads.

    Serial reads return whatever bytes have arrived: half a frame, three
    frames, or garbage. feed() keeps the leftovers between calls.

        reader = FrameReader()
        for payload in reader.feed(port.read(port.in_waiting)):
            handle(payload)

    Bad frames are counted (bad_frames), not raised. A frame that grows past
    max_frame_len without a delimiter is discarded, so endless garbage can't
    grow the buffer forever. (Real-time note: on the MCU this buffer is a fixed
    array; here a bytearray that is cleared, not reallocated, is close enough.)
    """

    def __init__(self, max_frame_len: int = 256) -> None:
        self.max_frame_len = max_frame_len
        self._buf = bytearray()
        self._overflowed = False
        self.good_frames = 0
        self.bad_frames = 0

    def feed(self, data: bytes) -> list[bytes]:
        payloads: list[bytes] = []
        for b in data:
            if b == DELIMITER:
                if self._overflowed:
                    self.bad_frames += 1
                elif self._buf:
                    payload = decode_frame(bytes(self._buf))
                    if payload is None:
                        self.bad_frames += 1
                    else:
                        self.good_frames += 1
                        payloads.append(payload)
                # an empty frame (two delimiters in a row) is just idle, ignore it
                self._buf.clear()
                self._overflowed = False
            elif not self._overflowed:
                if len(self._buf) >= self.max_frame_len:
                    self._overflowed = True
                    self._buf.clear()
                else:
                    self._buf.append(b)
        return payloads
