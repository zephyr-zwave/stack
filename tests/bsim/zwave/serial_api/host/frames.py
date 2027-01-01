# Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
# SPDX-License-Identifier: Apache-2.0
"""A Serial API host (5023) that checks the module's frames, one by one.

Usage: frames.py <sim_pace> <simulation id> <device number> <output of the controller> <test>
The test is the function to run, below. Each starts with a module that knows no network.
The simulation stands still but for the milliseconds that this script asks for.
"""

import os
import re
import subprocess
import sys
import time
import tty

SOF, ACK, NAK, CAN = 0x01, 0x06, 0x15, 0x18
REQ, RES = 0, 1
# Session identifiers for callbacks
SEND, ADD, REMOVE, OTHER = 0x11, 0x12, 0x13, 0x14
LIGHT = 2
# Its first NodeID in Long Range, and the most data for it there
LR_LIGHT, LR_MAX_DATA = 256, 176
# RF Regions: Europe, and the same with Long Range
EU, EU_LR = 0x00, 0x0B
# A NodeID that nobody has
ABSENT = 9
# Tx options: ACK, routes, Explore Frame
ACK_ONLY, ALL_OPTIONS = 0x01, 0x25
# Longest time to send a frame to a node that is not there
SEND_MS = 15000
# The light enters learn mode every minute
LEARN_MS = 70000
NIF_LIGHT = bytes([0x04, 0x10])  # Basic: routing end node; Generic: Binary Switch
NIF_LR_LIGHT = bytes([0x03, 0x10])  # Basic: end node


class Host:
    """The serial port and the clock."""

    def __init__(self, pace, sim_id, dev, log):
        self.now = 0
        self.rx = b""
        self.pace = subprocess.Popen(
            [pace, sim_id, dev], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True
        )
        path = None
        for _ in range(600):
            with open(log) as f:
                found = re.search(r"uart1 connected to pseudotty: (\S+)", f.read())
            if found:
                path = found[1]
                break
            time.sleep(0.1)
        assert path, "the controller did not start"
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        tty.setraw(self.fd)
        self.wait_ok()

    def wait_ok(self):
        assert self.pace.stdout.readline() == "ok\n", "the simulation ended"

    def step(self, ms=1):
        """Let time pass and collect what came."""
        self.pace.stdin.write(f"{ms}\n")
        self.pace.stdin.flush()
        self.wait_ok()
        self.now += ms
        try:
            self.rx += os.read(self.fd, 4096)
        except BlockingIOError:
            pass

    def write(self, *data):
        os.write(self.fd, bytes(data))

    def byte(self, timeout=100):
        """Next byte from the module, or None."""
        end = self.now + timeout
        while not self.rx and self.now < end:
            self.step()
        if not self.rx:
            return None
        b, self.rx = self.rx[0], self.rx[1:]
        return b

    def raw(self, timeout=100):
        """Next frame, not acknowledged: (type, command, payload), or None."""
        b = self.byte(timeout)
        if b is None:
            return None
        assert b == SOF, f"0x{b:02x} instead of a frame"
        n = self.byte()
        body = [self.byte() for _ in range(n)]
        assert checksum([n, *body[:-1]]) == body[-1], "bad checksum"
        return body[0], body[1], bytes(body[2:-1])

    def frame(self, timeout=100):
        """Next frame, acknowledged."""
        f = self.raw(timeout)
        if f:
            self.write(ACK)
        return f

    def expect(self, kind, cmd, *payload, timeout=100):
        """Expect a frame; None in the payload is any byte. Returns the whole payload."""
        f = self.frame(timeout)
        assert f and f[:2] == (kind, cmd), f"{f} instead of {kind}, 0x{cmd:02x}"
        got = f[2]
        assert len(got) >= len(payload) and all(
            p is None or p == g for p, g in zip(payload, got)
        ), f"0x{cmd:02x}: {got.hex()} instead of {payload}"
        return got

    def silent(self, ms):
        """Expect nothing."""
        b = self.byte(ms)
        assert b is None, f"0x{b:02x} instead of nothing"

    def send(self, cmd, *payload, answer=ACK):
        """Send a request and expect the answer to the frame itself."""
        self.write(*request(cmd, *payload))
        got = self.byte()
        assert got == answer, f"0x{cmd:02x} answered with {got}"

    def ask(self, cmd, *payload):
        """Send a request and return the response."""
        self.send(cmd, *payload)
        return self.expect(RES, cmd)

    def close(self):
        self.pace.stdin.close()
        assert self.pace.wait() == 0


def checksum(data):
    c = 0xFF
    for b in data:
        c ^= b
    return c


def request(cmd, *payload):
    body = [len(payload) + 3, REQ, cmd, *payload]
    return [SOF, *body, checksum(body)]


def supported(mask):
    return {i * 8 + b + 1 for i, v in enumerate(mask) for b in range(8) if v & 1 << b}


def start(h):
    # API Started: reason unknown, no watchdog, listening, PC Controller, no Command Classes
    assert h.expect(REQ, 0x0A, timeout=1000) == bytes([0xFF, 0, 0x80, 2, 1, 0, 0])


def identity(h):
    caps = h.ask(0x07)
    assert caps[:8] == bytes([1, 0, 0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC])
    assert supported(caps[8:]) == {
        0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B, 0x10, 0x12, 0x13, 0x14,
        0x15, 0x16, 0x20, 0x2F, 0x37, 0x38, 0x3B, 0x3C, 0x3E, 0x3F, 0x41, 0x42, 0x46, 0x47, 0x48,
        0x49, 0x4A, 0x4B, 0x4C, 0x4D, 0x4F, 0x50, 0x51, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58,
        0x5E, 0x5F, 0x60, 0x61, 0x62, 0x63, 0x67, 0x68, 0x69, 0x6A, 0x6B, 0x6C, 0x80, 0x85,
        0x90, 0x92, 0x93, 0xAC, 0xBE, 0xBF, 0xD4, 0xD9, 0xDA, 0xDB, 0xDC,
        0xE9, 0xEA,
    }  # fmt: skip
    version = h.ask(0x15)
    assert len(version) == 13 and version.startswith(b"Z-Wave ") and version[12] == 1
    assert len(h.ask(0x09)) >= 5
    # The SIS of a network that it formed, alone in it
    assert h.ask(0x05) == bytes([0x3C])
    assert nodes(h) == {1}
    ids = h.ask(0x20)
    assert len(ids) == 5 and ids[4] == 1
    assert h.ask(0x56) == b"\1"
    assert h.ask(0x41, 1)[3] == 0x02
    assert h.ask(0x41, 200) == bytes(6)
    assert h.ask(0xEA) == bytes([0x12, 0x34] * 3 + [0])
    assert h.ask(0xBF) == b"\0"


def setup(h):
    """Z-Wave API Setup: transmit power, RF region and what else it has."""
    subs = h.ask(0x0B, 0x01)
    assert subs[:2] == bytes([0x01, 0xFF])
    assert supported(subs[2:]) == {
        0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x10, 0x11, 0x12, 0x13, 0x15, 0x16, 0x20,
        0x40, 0x80,
    }  # fmt: skip
    assert h.ask(0x0B, 0x10) == bytes([0x10, 46])
    # One that needs a value, without it: ignored
    h.send(0x0B, 0x40)
    h.silent(100)

    regions = h.ask(0x0B, 0x15)
    assert regions[:2] == bytes([0x15, 12]) and len(set(regions[2:])) == 12
    for region in regions[2:]:
        # With Long Range or without, and the region it includes
        rest = {0x09: (0x03, 0x01), EU_LR: (0x03, EU)}.get(region, (0x01, 0))
        assert h.ask(0x0B, 0x16, region) == bytes([0x16, region, *rest])
    assert h.ask(0x0B, 0x16, 0x0A) == bytes([0x16, 0xFE, 0, 0])
    assert h.ask(0x0B, 0x20) == bytes([0x20, 0x00])
    assert h.ask(0x0B, 0x40, 0x0A) == bytes([0x40, 0])

    # 3.5 dBm, measured 1.0; what does not fit in 8 bits; and one no radio has
    assert h.ask(0x0B, 0x04, 35, 10) == bytes([0x04, 1])
    assert h.ask(0x0B, 0x08) == bytes([0x08, 35, 10])
    assert h.ask(0x0B, 0x13) == bytes([0x13, 0, 35, 0, 10])
    assert h.ask(0x0B, 0x12, 0, 200, 0xFF, 0xF6) == bytes([0x12, 0])
    assert h.ask(0x0B, 0x12, 0, 140, 0xFF, 0xF6) == bytes([0x12, 1])
    assert h.ask(0x0B, 0x13) == bytes([0x13, 0, 140, 0xFF, 0xF6])
    assert h.ask(0x0B, 0x08) == bytes([0x08, 127, 0xF6])

    # Japan, in force after a restart: three channels and no 9.6 or 40 kbit/s
    speeds = h.ask(0x41, 1)[0] & 0x18
    assert h.ask(0x0B, 0x40, 0x20) == bytes([0x40, 1])
    assert h.ask(0x41, 1)[0] & 0x18 == speeds == 0x18
    assert h.ask(0x3B)[2] == 0x7F
    h.send(0x08)
    h.expect(REQ, 0x0A, 0x07)
    assert h.ask(0x0B, 0x20) == bytes([0x20, 0x20])
    assert h.ask(0x41, 1)[0] & 0x18 == 0


def radio(h):
    """What a host asks of the radio."""
    # RSSI: two channels in Europe
    h.step(10)
    rssi = h.ask(0x3B)
    assert len(rssi) == 4 and rssi[2:] == b"\x7f\x7f"
    # Busy from -70 dBm; values that are none, channels that are not there
    assert h.ask(0x3C, 0, 0xBA) == b"\1"
    for channel, dbm in ((0, 125), (0, 127), (3, 0xBA)):
        assert h.ask(0x3C, channel, dbm) == b"\0"

    # Transmit time: 0, then that of a Node Information Frame, then 0 again
    h.send(0x37)
    assert h.ask(0x38) == bytes(20)
    assert h.ask(0x12, 0xFF, 0, OTHER) == b"\1"
    h.expect(REQ, 0x12, OTHER, 0x00, timeout=1000)
    assert 0 < sum(h.ask(0x38)) < 40
    h.send(0x37)
    assert h.ask(0x38) == bytes(20)

    assert h.ask(0xD4, 3) == b"\1"
    h.send(0x90, 1)
    h.silent(100)
    # Receiver off and on, then the radio off for good: nothing goes out
    assert h.ask(0x10, 0) == b"\1"
    assert h.ask(0x10, 1) == b"\1"
    assert h.ask(0xD9) == b"\1"
    assert h.ask(0x12, 0xFF, 0, OTHER) == b"\1"
    h.expect(REQ, 0x12, OTHER, 0x02, timeout=1000)


def aes(h):
    """FIPS 197, appendix C.1."""
    data = bytes.fromhex("000102030405060708090a0b0c0d0e0f00112233445566778899aabbccddeeff")
    assert h.ask(0x67, *data).hex() == "69c4e0d86a7b0430d8cdb78070b4c55a"


def nodes(h):
    init = h.ask(0x02)
    assert init[1:3] == bytes([0x08, 29]) and len(init) == 34
    return supported(init[3:32])


def link(h):
    """The frame layer (5023 chapter 3)."""
    good = request(0x56)
    h.write(*good[:-1], good[-1] ^ 1)
    assert h.byte() == NAK
    h.silent(100)

    # A frame cut short is dropped without a word
    h.write(*good[:3])
    h.silent(2000)

    # A command that is not there, one that is too short: taken, but no response
    h.send(0xEE)
    h.send(0x41)
    h.silent(100)

    # No ACK: four times in all, each later than the last
    h.send(0x56)
    first = h.raw()
    for wait in (1600 + 100, 1600 + 1100, 1600 + 2100):
        began = h.now
        assert h.raw(wait + 200) == first
        assert abs(h.now - began - wait) < 50, f"sent again after {h.now - began} ms"
    h.silent(6000)

    # NAK and CAN: again after the back-off
    for refusal in (NAK, CAN):
        h.send(0x56)
        first = h.raw()
        h.write(refusal)
        assert h.raw(300) == first
        h.write(ACK)
        h.silent(2000)

    # Both send at once: the host yields
    h.send(0x56)
    h.raw()
    h.write(*request(0x05))
    assert h.byte() == CAN
    h.write(ACK)
    h.silent(100)
    assert len(h.ask(0x05)) == 1

    # The host sets how long the module waits: 200 ms and 100 ms
    assert h.ask(0x06, 20, 10) == bytes([160, 150])
    h.send(0x56)
    first = h.raw()
    began = h.now
    assert h.raw(500) == first and abs(h.now - began - 300) < 50
    h.write(ACK)
    h.write(*good[:3])
    h.silent(150)
    assert h.ask(0x06, 160, 150) == bytes([20, 10])

    # Garbage between frames
    h.write(0x00, 0xFF, ACK, NAK)
    assert len(h.ask(0x05)) == 1


def soft_reset(h):
    # Its Command Classes, and API Started tells them
    h.send(0x03, 0x01, 0x02, 0x07, 2, 0x5E, 0x9F)
    # One Command Class said, none there: ignored
    h.send(0x03, 0x01, 0x02, 0x01, 1)
    h.send(0x08)
    assert h.expect(REQ, 0x0A) == bytes([0x07, 0, 0x80, 2, 7, 2, 0x5E, 0x9F, 0])


def add_light(h, node=LIGHT, start=(0x4A, 0xC1)):
    """Add the light, which then waits for S2 bootstrapping."""
    h.send(*start, ADD)
    h.expect(REQ, 0x4A, ADD, 0x01, 0)
    h.expect(REQ, 0x4A, ADD, 0x02, 0, timeout=LEARN_MS)
    nif = h.expect(REQ, 0x4A, ADD, 0x03, node, timeout=10000)
    assert nif[3] == len(nif) - 4 and nif[4:6] == NIF_LIGHT and 0x5E in nif[7:]
    h.expect(REQ, 0x4A, ADD, 0x05, node, timeout=30000)
    h.send(0x4A, 0x05, ADD)
    h.expect(REQ, 0x4A, ADD, 0x06, node)
    h.silent(20000)


def restore(h, node, *routes):
    """Put a node in the node list that is not there."""
    for sub, *data in (
        (0x00,),
        (0x01, 0xC0, 0xFF, 0xEE, 0x05, 1),
        (0x02, node, 0xD3, 0x9C, 0x01, 0x10, 0x01),
        (0x03, node, 0x01, *[0] * 28),
        (0x04, node, len(routes), *[b for route in routes for b in route]),
    ):
        assert h.ask(0x2F, sub, *data, OTHER) == bytes([sub, 0]), f"sub command {sub}"
        h.expect(REQ, 0x2F, OTHER, 0)


def add_remove(h):
    """Add a light and remove it."""
    # Started, then stopped before a node came
    h.send(0x4A, 0x81, ADD)
    h.expect(REQ, 0x4A, ADD, 0x01, 0)
    h.send(0x4A, 0x05, ADD)
    h.expect(REQ, 0x4A, ADD, 0x06, 0)
    # Not for Z-Wave Long Range
    h.send(0x4A, 0xE1, ADD)
    h.expect(REQ, 0x4A, ADD, 0x07, 0)

    add_light(h)
    assert nodes(h) == {1, LIGHT}
    assert h.ask(0x05) == bytes([0x1C])
    assert h.ask(0x41, LIGHT)[3:5] == NIF_LIGHT

    # The primary controller of the light cannot leave
    assert h.ask(0x50, 0x82, OTHER) == b"\0"

    # One node alone may leave: not one that is not there
    h.send(0x3F, 0xC1, ABSENT, REMOVE)
    h.expect(REQ, 0x3F, REMOVE, 0x01, 0)
    h.expect(REQ, 0x3F, REMOVE, 0x07, 0)
    h.send(0x3F, 0xC1, LIGHT, REMOVE)
    h.expect(REQ, 0x3F, REMOVE, 0x01, 0)
    h.expect(REQ, 0x3F, REMOVE, 0x02, 0, timeout=LEARN_MS)
    h.expect(REQ, 0x3F, REMOVE, 0x03, LIGHT, timeout=10000)
    h.expect(REQ, 0x3F, REMOVE, 0x06, LIGHT, timeout=10000)
    assert nodes(h) == {1}

    # Any node
    add_light(h, LIGHT + 1)
    h.send(0x4B, 0xC1, REMOVE)
    h.expect(REQ, 0x4B, REMOVE, 0x01, 0)
    h.expect(REQ, 0x4B, REMOVE, 0x02, 0, timeout=LEARN_MS)
    h.expect(REQ, 0x4B, REMOVE, 0x03, LIGHT + 1, timeout=10000)
    h.expect(REQ, 0x4B, REMOVE, 0x06, LIGHT + 1, timeout=10000)
    h.send(0x4B, 0x05, 0)
    assert nodes(h) == {1}


def send(h):
    """Frames to a light, and to a node that is not there."""
    add_light(h)
    # Basic Get, answered with a Basic Report
    assert h.ask(0x13, LIGHT, 2, 0x20, 0x02, ALL_OPTIONS, SEND) == b"\1"
    assert len(h.expect(REQ, 0x13, SEND, 0x00, timeout=1000)) == 2
    h.expect(REQ, 0x04, 0x00, LIGHT, None, 0x20, 0x03, timeout=2000)

    # The same with a Tx Status Report: no repeater, both RSSI, 1 attempt
    assert h.ask(0x0B, 0x02, 1) == bytes([0x02, 1])
    assert h.ask(0x13, LIGHT, 2, 0x20, 0x02, ACK_ONLY, SEND) == b"\1"
    report = h.expect(REQ, 0x13, SEND, 0x00, timeout=1000)[2:]
    assert len(report) == 24 and report[2] == 0 and report[3] != 0x7F, report.hex()
    assert report[4:8] == b"\x7f" * 4 and report[11:15] == bytes(4)
    assert report[15] in (2, 3) and report[16] == 1 and report[17:19] == bytes(2)
    assert report[19] != 127 and report[20:] == b"\x7f" * 4
    h.expect(REQ, 0x04, 0x00, LIGHT, None, 0x20, 0x03, timeout=2000)
    # No Operation
    assert h.ask(0xE9, LIGHT, ACK_ONLY, SEND) == b"\1"
    assert len(h.expect(REQ, 0xE9, SEND, 0x00, timeout=1000)) == 26
    assert h.ask(0xE9, ABSENT, ACK_ONLY, SEND) == b"\1"
    report = h.expect(REQ, 0xE9, SEND, 0x01, timeout=SEND_MS)[2:]
    assert report[3] == 0x7F
    assert h.ask(0x0B, 0x02, 0) == bytes([0x02, 1])

    # Without an ACK, a node that is not there is no failure
    assert h.ask(0x13, ABSENT, 2, 0x20, 0x02, 0x00, SEND) == b"\1"
    h.expect(REQ, 0x13, SEND, 0x00, timeout=1000)
    # Test frames: at the usual power, 9 dB below, and more than that
    for power in (0, 9):
        assert h.ask(0xBE, LIGHT, power, SEND) == b"\1"
        h.expect(REQ, 0xBE, SEND, 0x00, timeout=1000)
    assert h.ask(0xBE, LIGHT, 10, SEND) == b"\0"

    # Multicast: the light and another one; Basic Set, then see that it came
    assert h.ask(0x14, 2, LIGHT, ABSENT, 3, 0x20, 0x01, 0xFF, 0x00, SEND) == b"\1"
    h.expect(REQ, 0x14, SEND, 0x00, timeout=1000)
    assert h.ask(0x13, LIGHT, 2, 0x20, 0x02, ACK_ONLY, SEND) == b"\1"
    h.expect(REQ, 0x13, SEND, 0x00, timeout=1000)
    h.expect(REQ, 0x04, 0x00, LIGHT, None, 0x20, 0x03, 0xFF, timeout=2000)
    # No destination; more destinations or data than there are bytes
    for bad in ((0, 1, 0x20, 0, SEND), (9, LIGHT, 1, 0x20, 0, SEND), (1, LIGHT, 9, 0x20, 0, SEND)):
        assert h.ask(0x14, *bad) == b"\0"

    # Its Node Information Frame
    assert h.ask(0x60, LIGHT) == b"\1"
    h.expect(REQ, 0x49, 0x84, LIGHT, None, *NIF_LIGHT, timeout=3000)
    assert h.ask(0x60, ABSENT) == b"\1"
    h.expect(REQ, 0x49, 0x81, 0, timeout=SEND_MS)
    # A length that is not true, and one that is too long
    assert h.ask(0x13, LIGHT, 9, 0x20, 0x02, ALL_OPTIONS, SEND) == b"\0"
    assert h.ask(0x13, LIGHT, 47, *[0] * 47, ALL_OPTIONS, SEND) == b"\0"


def abort(h):
    """A frame given up, the time it takes otherwise, and the next one."""
    restore(h, ABSENT)
    took = []
    # At once, and while the answer to an Explore Frame is awaited
    for stop in (None, 20, 2000, None):
        began = h.now
        assert h.ask(0x13, ABSENT, 2, 0x20, 0x02, ALL_OPTIONS, SEND) == b"\1"
        if stop:
            h.step(stop)
            h.send(0x16)
        h.expect(REQ, 0x13, SEND, 0x02 if stop else 0x01, timeout=SEND_MS)
        took.append(h.now - began)
    assert took[1] < took[0] / 2 and took[2] < 2200 < took[0], took
    # With nothing on the air: no response, and no harm to what follows
    h.send(0x16)
    h.silent(100)
    assert h.ask(0x13, ABSENT, 2, 0x20, 0x02, ACK_ONLY, SEND) == b"\1"
    h.expect(REQ, 0x13, SEND, 0x01, timeout=SEND_MS)


def neighbors(h):
    """They find each other, and both repeat."""
    add_light(h)
    for cmd in ((0x48, LIGHT), (0x68, LIGHT, 1), (0x68, LIGHT, 2)):
        h.send(*cmd, OTHER)
        h.expect(REQ, cmd[0], OTHER, 0x21)
        h.expect(REQ, cmd[0], OTHER, 0x22, timeout=15000)
        assert supported(h.ask(0x80, LIGHT, 0, 0)) == {1}
    assert supported(h.ask(0x80, 1, 0, 1)) == {LIGHT}
    assert supported(h.ask(0x80, LIGHT, 0, 1)) == {1}
    h.send(0x48, ABSENT, OTHER)
    h.expect(REQ, 0x48, OTHER, 0x23)


def routes(h):
    """Routes of the light and of the controller itself."""
    add_light(h)
    assert h.ask(0x46, LIGHT, 1, OTHER) == b"\1"
    h.expect(REQ, 0x46, OTHER, 0x00, timeout=5000)
    assert h.ask(0x47, LIGHT, OTHER) == b"\1"
    h.expect(REQ, 0x47, OTHER, 0x00, timeout=5000)
    # To the SUC, with a priority route in direct range, and none
    for cmd, *route in ((0x51,), (0x58, 0, 0, 0, 0, 3), (0x55,), (0x4F, 1, 0, 0, 0, 0, 3)):
        assert h.ask(cmd, LIGHT, *route, OTHER) == b"\1"
        h.expect(REQ, cmd, OTHER, 0x00, timeout=5000)
    assert h.ask(0x46, ABSENT, 1, OTHER) == b"\1"
    h.expect(REQ, 0x46, OTHER, 0x02, timeout=5000)

    # The controller's own route: the last one that worked, one that was set
    last = h.ask(0x92, LIGHT)
    assert last[:6] == bytes([LIGHT, 0x01, 0, 0, 0, 0]) and last[6] in (2, 3), last.hex()
    assert h.ask(0x85, LIGHT) == bytes([1, 0x01, last[6] - 1, 0, 0, 0, 0])
    assert h.ask(0x93, LIGHT, 0, 0, 0, 0, 2) == bytes([LIGHT, 1])
    assert h.ask(0x92, LIGHT) == bytes([LIGHT, 0x10, 0, 0, 0, 0, 2])
    assert h.ask(0x85, LIGHT)[:7] == bytes([2, 0x00, 1, 0, 0, 0, 0])
    # No such data rate, no such repeater, no such node
    assert h.ask(0x93, LIGHT, 0, 0, 0, 0, 0) == bytes([LIGHT, 0])
    assert h.ask(0x93, LIGHT, ABSENT, 0, 0, 0, 2) == bytes([LIGHT, 0])
    assert h.ask(0x93, ABSENT, 0, 0, 0, 0, 2) == bytes([ABSENT, 0])
    assert h.ask(0x93, LIGHT) == bytes([LIGHT, 1])
    assert h.ask(0x92, LIGHT)[1] == 0x01
    assert h.ask(0x92, ABSENT)[1] == 0x00
    assert h.ask(0x85, ABSENT) == h.ask(0x85, 1) == b"\0"


def failed_node(h):
    """A node that is not there is replaced by the light; one that answers is not."""
    restore(h, ABSENT)
    # Not known to have failed yet; no session
    for cmd in (0x61, 0x63):
        assert h.ask(cmd, ABSENT, OTHER) == b"\x08"
    assert h.ask(0x62, ABSENT) == b"\0"
    assert h.ask(0x13, ABSENT, 2, 0x20, 0x02, ACK_ONLY, SEND) == b"\1"
    h.expect(REQ, 0x13, SEND, 0x01, timeout=SEND_MS)
    assert h.ask(0x62, ABSENT) == b"\1"
    assert h.ask(0x63, ABSENT, 0) == b"\x04"

    assert h.ask(0x63, ABSENT, OTHER) == b"\0"
    h.expect(REQ, 0x63, OTHER, 0x03, timeout=SEND_MS)
    h.expect(REQ, 0x63, OTHER, 0x04, timeout=LEARN_MS + 30000)
    assert nodes(h) == {1, ABSENT} and h.ask(0x62, ABSENT) == b"\0"
    h.silent(20000)
    assert h.ask(0x13, ABSENT, 2, 0x20, 0x02, ACK_ONLY, SEND) == b"\1"
    h.expect(REQ, 0x13, SEND, 0x00, timeout=1000)
    h.expect(REQ, 0x04, 0x00, ABSENT, None, 0x20, 0x03, timeout=2000)
    assert h.ask(0x61, ABSENT, OTHER) == b"\x08"

    # It misses a frame, for the controller is in another region, and then answers again
    for cmd in (0x61, 0x63):
        for region, status in ((0x20, 0x01), (0x00, None)):
            assert h.ask(0x0B, 0x40, region) == bytes([0x40, 1])
            h.send(0x08)
            h.expect(REQ, 0x0A, 0x07)
            if status:
                assert h.ask(0x13, ABSENT, 2, 0x20, 0x02, ACK_ONLY, SEND) == b"\1"
                h.expect(REQ, 0x13, SEND, status, timeout=SEND_MS)
        assert h.ask(cmd, ABSENT, OTHER) == b"\0"
        h.expect(REQ, cmd, OTHER, 0x00, timeout=SEND_MS)
    assert nodes(h) == {1, ABSENT} and h.ask(0x62, ABSENT) == b"\0"


def removed_node(h):
    """A node that is not there is removed."""
    restore(h, ABSENT)
    assert h.ask(0x13, ABSENT, 2, 0x20, 0x02, ACK_ONLY, SEND) == b"\1"
    h.expect(REQ, 0x13, SEND, 0x01, timeout=SEND_MS)
    assert h.ask(0x61, ABSENT, OTHER) == b"\0"
    h.expect(REQ, 0x61, OTHER, 0x01, timeout=SEND_MS)
    assert nodes(h) == {1} and h.ask(0x62, ABSENT) == b"\0"


def network_restore(h):
    """A network from a backup, over a restart."""
    # In direct range at 40 kbit/s
    restore(h, ABSENT, (0x00, 0x01, 0, 0, 0, 0), (0x04, 0x01, 0, 0, 0, 0))
    # A node that is not in the list, a length that is not true, a sub command that is not there
    for bad, status in (((0x03, 8, *[0] * 29), 1), ((0x04, ABSENT, 2, 0), 1), ((0x05,), 4)):
        assert h.ask(0x2F, *bad, OTHER) == bytes([bad[0], status])
        h.expect(REQ, 0x2F, OTHER, status)
    # Not over a network that has nodes
    assert h.ask(0x2F, 0x01, 1, 2, 3, 4, 1, OTHER) == bytes([0x01, 1])
    h.expect(REQ, 0x2F, OTHER, 1)
    assert h.ask(0x2F, 0xFF, OTHER) == bytes([0xFF, 0])
    h.expect(REQ, 0x2F, OTHER, 0)
    h.expect(REQ, 0x0A, timeout=1000)
    assert h.ask(0x20) == bytes([0xC0, 0xFF, 0xEE, 0x05, 1])
    assert nodes(h) == {1, ABSENT}
    # Its primary controller and SIS
    assert h.ask(0x56) == b"\1" and h.ask(0x05) == bytes([0x1C])
    assert h.ask(0x41, ABSENT) == bytes([0xD3, 0x9C, 0x01, 0x04, 0x10, 0x01])
    assert supported(h.ask(0x80, 1, 0, 0)) == {ABSENT}
    assert h.ask(0x85, ABSENT) == bytes([1, 0x00, 0x01, 0, 0, 0, 0])


def firmware_update(h):
    """An image for MCUboot, in chunks. That it gets installed is for a board to show."""

    def update(status, sub, *fields):
        assert h.ask(0x3E, sub, *fields, OTHER) == bytes([sub, status])
        h.expect(REQ, 0x3E, OTHER, status, timeout=1000)

    def write(status, offset, data):
        update(status, 0x01, *offset.to_bytes(4, "big"), *len(data).to_bytes(2, "big"), *data)

    # Not prepared; no such sub command, target; no bootloader
    write(0x0B, 0, b"\0")
    update(0x0B, 0x02, 0x01)
    update(0xFF, 0x03)
    update(0x0A, 0x02, 0x03)
    update(0x03, 0x02, 0x02)

    # Not an image
    update(0x00, 0x00)
    write(0x00, 0, bytes(100))
    update(0x05, 0x02, 0x01)

    update(0x00, 0x00)
    image = (0x96F3B83D).to_bytes(4, "little") + bytes(range(251)) * 5
    for i in range(0, len(image), 101):
        write(0x00, i, image[i : i + 101])
    # A gap, and one that is shorter than it says
    write(0x01, len(image) + 1, b"\0")
    update(0x01, 0x01, *len(image).to_bytes(4, "big"), 0, 9, 1)
    update(0x00, 0x02, 0x01)
    h.expect(REQ, 0x0A, timeout=1000)


def security(h):
    """Network Layer Security: the host encrypts what the network says to a node."""
    add_light(h)
    assert h.ask(0x6B, LIGHT) == h.ask(0x6B, ABSENT) == bytes(2)
    assert h.ask(0x6B, 1) == bytes([1, 0])
    assert h.ask(0x6A, ABSENT) == b"\0"
    assert h.ask(0x6A, LIGHT) == b"\1"
    assert h.ask(0x6B, LIGHT) == h.ask(0x6B, 1) == bytes([1, 1])

    # Return routes, supervised. The light has no keys: they go to it as they are
    assert h.ask(0x46, LIGHT, 1, OTHER) == b"\1"
    request = h.expect(REQ, 0x6C, LIGHT, None, 0x01, 0x0C)
    assert request[-3] == 0 and request[-2] == 0x80 and request[-1] != 0
    assert request[1] == len(request) - 5
    h.expect(REQ, 0x46, OTHER, 0x00)
    data = request[2:-3]
    assert h.ask(0xAC, LIGHT, len(data), *data, 0, SEND) == b"\1"
    h.expect(REQ, 0xAC, SEND, 0x00, timeout=1000)
    h.send(0x6C, request[-1], 0x00)
    assert h.ask(0xAC, LIGHT, 9, 1, 0x0C, 0, SEND) == b"\0"

    # A neighbour discovery: its answers count if they were encrypted, not in the clear
    h.send(0x48, LIGHT, OTHER)
    h.expect(REQ, 0x48, OTHER, 0x21)
    find = h.expect(REQ, 0x6C, LIGHT, None, 0x01, 0x04, timeout=1000)
    assert find[-2] == 0x80
    assert h.ask(0x69, LIGHT, 0x00, 2, 0x01, 0x07) == b"\0"
    assert h.ask(0x69, LIGHT, 0x01, 9, 0x01, 0x07) == b"\0"
    assert h.ask(0x69, LIGHT, 0x01, 2, 0x01, 0x07) == b"\1"
    get = h.expect(REQ, 0x6C, LIGHT, None, 0x01, 0x05, timeout=1000)
    assert get[-2] == 0x00
    assert h.ask(0x69, LIGHT, 0x01, 4, 0x01, 0x06, 0x01, 0x01) == b"\1"
    h.expect(REQ, 0x48, OTHER, 0x22, timeout=15000)

    # It is kept over a restart
    h.send(0x08)
    h.expect(REQ, 0x0A, 0x07)
    assert h.ask(0x6B, LIGHT) == bytes([1, 1])


def smart_start(h):
    """The light is no SmartStart node, so nobody comes; and it waits for one at a time."""
    h.send(0x4A, 0x49, 0)
    h.send(0x4A, 0xC8, ADD, *range(8))
    h.expect(REQ, 0x4A, ADD, 0x01, 0)
    h.expect(REQ, 0x4A, ADD, 0x07, 0, timeout=25000)
    # HomeIDs that are not there
    h.send(0x4A, 0xC8, ADD)
    h.expect(REQ, 0x4A, ADD, 0x07, 0)
    h.send(0x4A, 0x05, ADD)
    h.expect(REQ, 0x4A, ADD, 0x06, 0)


def roles(h):
    """The SUC role and learn mode, alone in the network."""
    assert h.ask(0x53, OTHER) == b"\1"
    h.expect(REQ, 0x53, OTHER, 0x03)
    # No SUC: only then may the primary controller go to another one
    h.send(0x4D, 0xC1, ADD)
    h.expect(REQ, 0x4D, ADD, 0x01, 0)
    h.expect(REQ, 0x4D, ADD, 0x23, 0)
    for on, caps in ((0, 0x28), (1, 0x3C)):
        assert h.ask(0x54, 1, on, 0x25, 1, OTHER) == b"\1"
        h.expect(REQ, 0x54, OTHER, 0x05)
        assert h.ask(0x05) == bytes([caps]) and h.ask(0x56) == bytes([on])
        assert h.ask(0x57, 9, 0x25, OTHER) == b"\1"
        h.expect(REQ, 0x57, OTHER, 0x02)
    assert h.ask(0x54, 9, 1, 0x25, 1, OTHER) == b"\0"

    # A SUC that is the primary controller needs no new one
    h.send(0x4C, 0xC1, ADD)
    h.expect(REQ, 0x4C, ADD, 0x01, 0)
    h.expect(REQ, 0x4C, ADD, 0x23, 0)

    home = h.ask(0x20)
    assert h.ask(0x50, 0x84, OTHER) == b"\0"
    assert h.ask(0x5E) == h.ask(0x5F) == b"\0"
    for stop in (True, False):
        assert h.ask(0x50, 0x81, OTHER) == b"\1"
        assert h.expect(REQ, 0x50) == bytes([OTHER, 0x01, 0, 0])
        assert h.ask(0x20) != home
        assert h.ask(0x5E) == b"\1"
        if stop:
            assert h.ask(0x50, 0x00, 0) == b"\1"
        else:
            assert h.expect(REQ, 0x50, timeout=30000) == bytes([OTHER, 0x07, 0, 0])
        # Nobody took it: back in its own
        assert h.ask(0x20) == home


def wide(node):
    """A NodeID of 16 bits."""
    return node.to_bytes(2, "big")


def long_range(h):
    """Restart in Europe with Long Range, then with NodeIDs of 16 bits."""
    assert h.ask(0x0B, 0x40, EU_LR) == bytes([0x40, 1])
    h.send(0x08)
    # Supported protocols: Long Range
    assert h.expect(REQ, 0x0A, 0x07)[-1] == 1
    assert h.ask(0x0B, 0x80, 2) == bytes([0x80, 1])


def lr_nodes(h):
    """The nodes of Long Range."""
    more, offset, length, *mask = h.ask(0xDA, 0)
    assert (more, offset, length) == (0, 0, len(mask))
    return {n + LR_LIGHT - 1 for n in supported(mask)}


def home_ids():
    """The HomeIDs that the light asks on, and gets its answer on, by its DSK."""
    with open(os.environ["LIGHT_LOG"]) as f:
        digits = re.search(r"QR code \d{12}(\d{40})", f.read())[1]
    dsk = b"".join(wide(int(digits[i : i + 5])) for i in range(0, 40, 5))
    return b"".join(bytes([dsk[i] | 0xC0, *dsk[i + 1 : i + 3], dsk[i + 3] & 0xFE]) for i in (8, 12))


def later(h, cmd, *payload, but):
    """Expect a request after any number of others, that have this command or first byte."""
    while (f := h.frame(40000)) and but in (f[1], f[2][0]):
        pass
    assert f and f[1] == cmd and f[2].startswith(bytes(payload)), f"{f} instead of {payload}"
    return f[2]


def add_lr_light(h, node=wide(LR_LIGHT)):
    """Add the light by SmartStart. It leaves after 30 s, as nobody gives it keys."""
    long_range(h)
    none = bytes(len(node))
    if len(node) == 1:
        assert h.ask(0x0B, 0x80, 1) == bytes([0x80, 1])
    h.send(0x4A, 0x49, 0)
    # It asks in both networks
    prime = later(h, 0x49, 0x87, *none, but=0x85)[1 + len(node) :]
    assert prime[0] == len(prime) - 1 and prime[5] == len(prime) - 9, prime.hex()
    assert prime[1:5] == home_ids()[:4] and prime[6:8] == NIF_LR_LIGHT
    h.send(0x4A, 0xE8, ADD, *home_ids())
    h.expect(REQ, 0x4A, ADD, 0x01, *none)
    for status, who in ((0x02, none), (0x03, node), (0x05, node)):
        later(h, 0x4A, ADD, status, *who, but=0x49)


def lr_setup(h):
    """What a host sets for Long Range, and that it stays."""
    assert h.ask(0xDB) == bytes([0, 0])
    long_range(h)
    # Europe starts on channel B, which may be used ten times as long as A
    assert h.ask(0xDB) == bytes([2, 0])
    ids = h.ask(0x20)
    assert len(ids) == 6 and ids[4:] == wide(1)
    assert h.ask(0x56) == wide(1)
    assert h.ask(0x0B, 0x11) == bytes([0x11, LR_MAX_DATA])
    # Its highest NodeID: the one of now, the one it can be
    assert h.ask(0x0B, 0x07) == bytes([0x07, *wide(4000), *wide(4000)])
    for top, ok in ((255, 0), (4001, 0), (1000, 1)):
        assert h.ask(0x0B, 0x06, *wide(top)) == bytes([0x06, ok])
    # Its highest transmit power: -6 to 20 dBm
    for power, ok in ((-61, 0), (201, 0), (-60, 1), (140, 1)):
        assert h.ask(0x0B, 0x03, *power.to_bytes(2, "big", signed=True)) == bytes([0x03, ok])
    # Its channel
    for channel, ok in ((0, 0), (3, 0), (0xFF, 0), (1, 1)):
        assert h.ask(0xDC, channel) == bytes([ok])
    # That channel is the fourth
    assert len(h.ask(0x3B)) == 4
    assert h.ask(0x3C, 3, 0xBA) == b"\1" and h.ask(0x3C, 2, 0xBA) == b"\0"
    assert nodes(h) == {1} and lr_nodes(h) == set()
    h.send(0x08)
    h.expect(REQ, 0x0A, 0x07)
    assert h.ask(0x0B, 0x20) == bytes([0x20, EU_LR]) and h.ask(0xDB) == bytes([1, 0])
    assert h.ask(0x0B, 0x07)[1:3] == wide(1000)
    assert h.ask(0x0B, 0x05) == bytes([0x05, *wide(140)])
    assert h.ask(0x56) == wide(1)
    # No such size of NodeIDs: 8 bits
    assert h.ask(0x0B, 0x80, 3) == bytes([0x80, 0])
    assert h.ask(0x56) == b"\1"


def lr_add(h):
    """A node of Long Range in the lists, also after a restart."""
    add_lr_light(h)
    h.send(0x08)
    h.expect(REQ, 0x0A, 0x07)
    assert nodes(h) == {1} and lr_nodes(h) == {LR_LIGHT}
    assert h.ask(0xDA, 1) == bytes([0, 1, 0])
    # Listening; a Binary Switch
    info = h.ask(0x41, *wide(LR_LIGHT))
    assert info[0] & 0x80 and info[4] == NIF_LIGHT[1], info.hex()
    assert h.ask(0x05)[0] & 0x20 == 0


def lr_add_short(h):
    """With NodeIDs of 8 bits a host learns none of Long Range."""
    add_lr_light(h, b"\0")
    assert lr_nodes(h) == {LR_LIGHT}


def lr_send(h):
    """Frames to a node of Long Range."""
    add_lr_light(h)
    light = wide(LR_LIGHT)
    assert h.ask(0x0B, 0x02, 1) == bytes([0x02, 1])
    # On both channels of Long Range, for the light hears both
    for channel in (1, 2):
        assert h.ask(0xDC, channel) == b"\1"
        assert h.ask(0x13, *light, 2, 0x20, 0x02, ALL_OPTIONS, SEND) == b"\1"
        report = h.expect(REQ, 0x13, SEND, 0x00, timeout=2000)[2:]
        # No repeater, 100 kbit/s of Long Range on the fourth channel, and what the ACK says
        assert report[2] == 0 and report[8:10] == b"\3\3" and report[15] == 4, report.hex()
        assert report[3] != 0x7F and 0x7F not in (report[19], *report[21:23]), report.hex()
        # The noise at both ends: the simulated radio cannot measure it
        assert report[20] == report[23] == 0x7F, report.hex()
        h.expect(REQ, 0x04, 0x00, *light, None, 0x20, 0x03, timeout=2000)
    # Basic Set to it by multicast and to all nodes of Long Range, and what it reports then
    for value, command in ((0xFF, (0x14, 1, *light)), (0x00, (0x13, *wide(0xFFF)))):
        assert h.ask(*command, 3, 0x20, 0x01, value, ACK_ONLY, SEND) == b"\1"
        h.expect(REQ, command[0], SEND, 0x00, timeout=2000)
        assert h.ask(0x13, *light, 2, 0x20, 0x02, ACK_ONLY, SEND) == b"\1"
        h.expect(REQ, 0x13, SEND, 0x00, timeout=2000)
        report = h.expect(REQ, 0x04, 0x00, *light, None, 0x20, 0x03, timeout=2000)
        assert report[6] == value, report.hex()
    # As long as it may be, and longer
    data = [0x20, 0x01, 0xFF] + [0] * (LR_MAX_DATA - 3)
    assert h.ask(0x13, *light, LR_MAX_DATA, *data, ACK_ONLY, SEND) == b"\1"
    h.expect(REQ, 0x13, SEND, 0x00, timeout=2000)
    assert h.ask(0x13, *light, LR_MAX_DATA + 1, *data, 0, ACK_ONLY, SEND) == b"\0"
    assert h.ask(0x13, *wide(LIGHT), 47, *data[:47], ACK_ONLY, SEND) == b"\0"
    for cmd, *power in ((0xE9, ACK_ONLY), (0xBE, 6)):
        assert h.ask(cmd, *light, *power, SEND) == b"\1"
        h.expect(REQ, cmd, SEND, 0x00, timeout=1000)
    # Its Node Information Frame
    assert h.ask(0x60, *light) == b"\1"
    h.expect(REQ, 0x49, 0x84, *light, None, *NIF_LR_LIGHT, timeout=3000)


def lr_remove(h):
    """The light leaves when it is asked to."""
    add_lr_light(h)
    h.send(0x4B, 0xC1, REMOVE)
    h.expect(REQ, 0x4B, REMOVE, 0x01, 0, 0)
    for status in (0x02, 0x03, 0x06):
        node = bytes(2) if status == 0x02 else wide(LR_LIGHT)
        h.expect(REQ, 0x4B, REMOVE, status, *node, timeout=25000)
    assert lr_nodes(h) == set()


def lr_remove_foreign(h):
    """The light leaves the network of another controller: this one before it was reset."""
    add_lr_light(h)
    h.send(0x42, OTHER)
    h.expect(REQ, 0x42, OTHER, timeout=1000)
    assert lr_nodes(h) == set()
    h.send(0x4B, 0xC1, REMOVE)
    h.expect(REQ, 0x4B, REMOVE, 0x01, 0, 0)
    for status in (0x02, 0x03, 0x06):
        h.expect(REQ, 0x4B, REMOVE, status, 0, 0, timeout=25000)


def lr_failed_node(h):
    """The light left without a word: it is removed as a failed node, and not replaced."""
    add_lr_light(h)
    light = wide(LR_LIGHT)
    assert h.ask(0x61, *light, OTHER) == b"\x08"
    h.send(0x4A, 0x05, 0)
    h.step(60000)
    assert h.ask(0x13, *light, 2, 0x20, 0x02, ACK_ONLY, SEND) == b"\1"
    h.expect(REQ, 0x13, SEND, 0x01, timeout=SEND_MS)
    assert h.ask(0x62, *light) == b"\1"
    assert h.ask(0x61, *light, OTHER) == b"\0"
    h.expect(REQ, 0x61, OTHER, 0x01, timeout=SEND_MS)
    assert lr_nodes(h) == set() and h.ask(0x62, *light) == b"\0"


def long_ids(h):
    """Commands of the classic network with NodeIDs of 16 bits."""
    assert h.ask(0x0B, 0x80, 2) == bytes([0x80, 1])
    node, far = wide(ABSENT), wide(300)
    assert nodes(h) == {1}
    for sub, *data in (
        (0x00,),
        (0x01, 0xC0, 0xFF, 0xEE, 0x05, 1),
        (0x02, *node, 0xD3, 0x9C, 0x01, 0x10, 0x01),
        (0x02, *far, 0x80, 0x01, 0x04, 0x10, 0x01),
        (0x03, *node, 0x01, *[0] * 28),
    ):
        assert h.ask(0x2F, sub, *data, OTHER) == bytes([sub, 0]), f"sub command {sub}"
        h.expect(REQ, 0x2F, OTHER, 0)
    assert nodes(h) == {1, ABSENT} and lr_nodes(h) == {300}
    assert h.ask(0x41, *node)[4] == h.ask(0x41, *far)[4] == 0x10
    # Neighbours and the routing table: these have 8 bits, and 16 from zwave-js
    for first in (wide(1), b"\1"):
        assert supported(h.ask(0x80, *first, 0, 0)) == {ABSENT}
    # A priority route
    assert h.ask(0x93, *node, 0, 0, 0, 0, 2) == bytes([*node, 1])
    assert h.ask(0x92, *node) == bytes([*node, 0x10, 0, 0, 0, 0, 2])
    assert h.ask(0x85, *node) == h.ask(0x85, ABSENT) != b"\0"
    assert h.ask(0x93, *node) == bytes([*node, 1])
    assert h.ask(0x85, *far) == b"\0"
    # One NodeID short: ignored
    h.send(0x92, ABSENT)
    h.silent(100)
    # Return routes: two NodeIDs
    assert h.ask(0x46, *node, *wide(1), OTHER) == b"\1"
    h.expect(REQ, 0x46, OTHER, 0x01, timeout=5000)
    # Multicast, then one node that does not answer
    assert h.ask(0x14, 2, *node, *wide(LIGHT), 3, 0x20, 0x01, 0xFF, 0x00, SEND) == b"\1"
    h.expect(REQ, 0x14, SEND, 0x00, timeout=1000)
    assert h.ask(0x14, 2, *node, *wide(LIGHT), 3, 0x20, 0x01, 0x00, SEND) == b"\0"
    assert h.ask(0x13, *node, 2, 0x20, 0x02, ACK_ONLY, SEND) == b"\1"
    h.expect(REQ, 0x13, SEND, 0x01, timeout=SEND_MS)
    assert h.ask(0x62, *node) == b"\1"
    # Remove one node alone: not one that is not there
    h.send(0x3F, 0xC1, *wide(LIGHT), REMOVE)
    h.expect(REQ, 0x3F, REMOVE, 0x01, 0, 0)
    h.expect(REQ, 0x3F, REMOVE, 0x07, 0, 0)
    assert h.ask(0x61, *node, OTHER) == b"\0"
    h.expect(REQ, 0x61, OTHER, 0x01, timeout=SEND_MS)
    assert nodes(h) == {1} and lr_nodes(h) == {300}


def set_default(h):
    home = h.ask(0x20)
    h.send(0x42, OTHER)
    assert h.expect(REQ, 0x42, timeout=1000) == bytes([OTHER])
    assert h.ask(0x20)[:4] != home[:4]


host = Host(*sys.argv[1:5])
test = globals()[sys.argv[5]]
start(host)
test(host)
print(f"PASSED {test.__name__} at {host.now / 1000} s", flush=True)
host.close()
