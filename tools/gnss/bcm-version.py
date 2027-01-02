#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Ask a Broadcom BCM477x GNSS receiver for its version

The ROM of the BCM47765 answers this without firmware. An answer proves that the
bus, the GPIOs and the supplies work. This says nothing about positions.

The framing is from Broadcom's GPL drivers for Samsung phones (bbd_rpc_lh.c and
bcm_gps_regs.c), the version request from the Galaxy S10 port of Linux at
github.com/omnipha/linux-samsung-s10-exynos9820, where a BCM47752 answered it.
"""

import argparse
import os
import select
import struct
import sys
import time

ESC, SOP, EOP = 0xb0, 0x00, 0x01
STUFFED = {0xb0: 0x03, 0x11: 0x04, 0x13: 0x05}
UNSTUFFED = {v: k for k, v in STUFFED.items()}

# Each flag adds a byte to the header, in the order of the bits
FLAG_RELIABLE = 0x002
FLAG_SIZE_EXT = 0x040
FLAG_FLAGS_EXT = 0x080
FLAG_INTERNAL = 0x100
FLAG_IGNORE_SEQ = 0x200

SYNC_REQUEST, SYNC_RESPONSE = 0x00, 0x01
RPC_GET_VERSION, RPC_VERSION = 0x00, 0x03


def crc8(data):
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc << 1 ^ 0x4d if crc & 0x80 else crc << 1) & 0xff
    return crc >> 4 | (crc & 0xf) << 4


def encode(seq, flags, details, payload):
    """Build a frame, details are the header bytes of the flags"""
    body = bytes([len(payload), flags & 0xff]) + details + payload
    out = bytearray([ESC, SOP])
    for byte in bytes([seq]) + body + bytes([crc8(body)]):
        out += bytes([ESC, STUFFED[byte]]) if byte in STUFFED else bytes([byte])
    return bytes(out + bytes([ESC, EOP]))


def decode(raw):
    """Return the flags and the payload of an unstuffed frame, or None"""
    if len(raw) < 4 or crc8(raw[1:-1]) != raw[-1]:
        return None
    size, flags, pos = raw[1], raw[2], 3
    for bit in range(16):
        if not flags & 1 << bit:
            continue
        if pos >= len(raw) - 1:
            return None
        if 1 << bit == FLAG_SIZE_EXT:
            size |= raw[pos] << 8
        elif 1 << bit == FLAG_FLAGS_EXT:
            flags |= raw[pos] << 8
        pos += 1
    payload = raw[pos:-1]
    return (flags, payload) if len(payload) == size else None


def frames(fd, timeout):
    """Yield the valid frames that arrive until the timeout"""
    deadline = time.monotonic() + timeout
    raw, escaped = None, False
    while (left := deadline - time.monotonic()) > 0:
        if not select.select([fd], [], [], left)[0]:
            return
        data = os.read(fd, 4096)
        if not data:    # the device is gone
            return
        for byte in data:
            if byte in (0x11, 0x13):
                continue
            if not escaped:
                escaped = byte == ESC
                if not escaped and raw is not None:
                    raw.append(byte)
                continue
            escaped = False
            if byte == SOP:
                raw = bytearray()
            elif byte == EOP and raw is not None:
                frame, raw = decode(raw), None
                if frame:
                    yield frame
            elif byte in UNSTUFFED and raw is not None:
                raw.append(UNSTUFFED[byte])
            else:
                raw = None


def sync(fd):
    """Return the next sequence numbers, plain and reliable"""
    for sync_id in range(1, 4):
        # The receiver finds the interface with these bytes
        os.write(fd, b"\x80" * 32)
        time.sleep(0.1)
        flags = FLAG_FLAGS_EXT | FLAG_INTERNAL | FLAG_IGNORE_SEQ
        os.write(fd, encode(0, flags, bytes([flags >> 8, 0, 0]),
                            bytes([SYNC_REQUEST, sync_id])))
        for flags, payload in frames(fd, 1):
            if (flags & FLAG_INTERNAL and len(payload) >= 8 and
                    payload[0] == SYNC_RESPONSE and payload[1] == sync_id):
                return (payload[2] + 1) & 0xff, (payload[4] + 1) & 0xff
    sys.exit("no answer to the sync request, "
             "the receiver may need its firmware for that")


def version(fd):
    seq, reliable = sync(fd)
    os.write(fd, encode(seq, FLAG_RELIABLE, bytes([reliable]),
                        bytes([RPC_GET_VERSION, 0])))
    for flags, payload in frames(fd, 2):
        if flags & FLAG_INTERNAL or len(payload) < 3 or payload[0] != RPC_VERSION:
            continue
        # The length can have two bytes, also if it is short
        start = 3 if payload[1] & 0x80 else 2
        if len(payload) >= start + 12:
            return struct.unpack_from("<III", payload, start)
    sys.exit("in sync, but no answer to the version request")


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("device", nargs="?", default="/dev/gnss0")
    device = os.path.realpath(parser.parse_args().device)

    try:
        with open(f"/sys/class/gnss/{os.path.basename(device)}/type") as f:
            if f.read().strip() != "BCM":
                sys.exit(f"{device} is not a Broadcom receiver")
        fd = os.open(device, os.O_RDWR | os.O_NONBLOCK)
        print("ASIC %#010x, ROM %#010x, patch level %u" % version(fd))
    except OSError as e:
        sys.exit(f"{device}: {e.strerror}")


if __name__ == "__main__":
    main()
