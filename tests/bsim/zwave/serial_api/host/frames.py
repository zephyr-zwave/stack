# SPDX-License-Identifier: Apache-2.0
"""A Serial API host (5023) that checks the module's frames, one by one.

Usage: frames.py <sim_pace> <simulation id> <device number> <output of the controller>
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
# The light enters learn mode every minute
LEARN_MS = 70000
NIF_LIGHT = bytes([0x04, 0x10])  # Basic: routing end node; Generic: Binary Switch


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
        0x02, 0x03, 0x04, 0x05, 0x07, 0x08, 0x09, 0x0A, 0x0B, 0x13, 0x15, 0x16,
        0x20, 0x41, 0x42, 0x46, 0x47, 0x48, 0x49, 0x4A, 0x4B, 0x4D, 0x4F, 0x50, 0x51,
        0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x60, 0x61, 0x62, 0x80, 0x92, 0x93,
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
    # Setup: its sub commands, the longest payload, one that is not there
    assert h.ask(0x0B, 0x01) == bytes([0x01, 0x11, 0x01, 0x80])
    assert h.ask(0x0B, 0x10) == bytes([0x10, 46])
    assert h.ask(0x0B, 0x04) == bytes([0x00, 0x04])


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


def light(h):
    """Add a light, use it and remove it."""
    # Started, then stopped before a node came
    h.send(0x4A, 0x81, ADD)
    h.expect(REQ, 0x4A, ADD, 0x01, 0)
    h.send(0x4A, 0x05, ADD)
    h.expect(REQ, 0x4A, ADD, 0x06, 0)
    # Z-Wave Long Range is not there
    h.send(0x4A, 0xE1, ADD)
    h.expect(REQ, 0x4A, ADD, 0x07, 0)

    h.send(0x4A, 0xC1, ADD)
    h.expect(REQ, 0x4A, ADD, 0x01, 0)
    h.expect(REQ, 0x4A, ADD, 0x02, 0, timeout=LEARN_MS)
    nif = h.expect(REQ, 0x4A, ADD, 0x03, LIGHT, timeout=10000)
    assert nif[3] == len(nif) - 4 and nif[4:6] == NIF_LIGHT and 0x5E in nif[7:]
    h.expect(REQ, 0x4A, ADD, 0x05, LIGHT, timeout=30000)
    h.send(0x4A, 0x05, ADD)
    h.expect(REQ, 0x4A, ADD, 0x06, LIGHT)
    assert nodes(h) == {1, LIGHT}
    assert h.ask(0x05) == bytes([0x1C])
    assert h.ask(0x41, LIGHT)[3:5] == NIF_LIGHT
    # It waits for S2 bootstrapping first
    h.silent(20000)

    # Basic Get, answered with a Basic Report
    assert h.ask(0x13, LIGHT, 2, 0x20, 0x02, 0x25, SEND) == b"\1"
    h.expect(REQ, 0x13, SEND, 0x00, timeout=1000)
    h.expect(REQ, 0x04, 0x00, LIGHT, None, 0x20, 0x03, timeout=2000)

    assert h.ask(0x60, LIGHT) == b"\1"
    h.expect(REQ, 0x49, 0x84, LIGHT, None, *NIF_LIGHT, timeout=3000)
    # It answers: not a failed node
    assert h.ask(0x61, LIGHT, OTHER) == b"\0"
    h.expect(REQ, 0x61, OTHER, 0x00, timeout=5000)

    # Neighbours: they find each other, and both repeat
    h.send(0x48, LIGHT, OTHER)
    h.expect(REQ, 0x48, OTHER, 0x21)
    h.expect(REQ, 0x48, OTHER, 0x22, timeout=15000)
    assert supported(h.ask(0x80, LIGHT, 0, 0)) == {1}
    assert supported(h.ask(0x80, 1, 0, 1)) == {LIGHT}
    assert supported(h.ask(0x80, LIGHT, 0, 1)) == {1}
    h.send(0x48, 9, OTHER)
    h.expect(REQ, 0x48, OTHER, 0x23)

    # Return routes
    assert h.ask(0x46, LIGHT, 1, OTHER) == b"\1"
    h.expect(REQ, 0x46, OTHER, 0x00, timeout=5000)
    assert h.ask(0x47, LIGHT, OTHER) == b"\1"
    h.expect(REQ, 0x47, OTHER, 0x00, timeout=5000)
    # To the SUC, with a priority route in direct range, and none
    for cmd, *route in ((0x51,), (0x58, 0, 0, 0, 0, 3), (0x55,), (0x4F, 1, 0, 0, 0, 0, 3)):
        assert h.ask(cmd, LIGHT, *route, OTHER) == b"\1"
        h.expect(REQ, cmd, OTHER, 0x00, timeout=5000)

    # The controller's own route: the last one that worked, one that was set
    last = h.ask(0x92, LIGHT)
    assert last[:6] == bytes([LIGHT, 0x01, 0, 0, 0, 0]) and last[6] in (2, 3), last.hex()
    assert h.ask(0x93, LIGHT, 0, 0, 0, 0, 2) == bytes([LIGHT, 1])
    assert h.ask(0x92, LIGHT) == bytes([LIGHT, 0x10, 0, 0, 0, 0, 2])
    # No such data rate, no such repeater, no such node
    assert h.ask(0x93, LIGHT, 0, 0, 0, 0, 0) == bytes([LIGHT, 0])
    assert h.ask(0x93, LIGHT, 9, 0, 0, 0, 2) == bytes([LIGHT, 0])
    assert h.ask(0x93, 9, 0, 0, 0, 0, 2) == bytes([9, 0])
    assert h.ask(0x93, LIGHT) == bytes([LIGHT, 1])
    assert h.ask(0x92, LIGHT)[1] == 0x01
    assert h.ask(0x92, 9)[1] == 0x00

    assert h.ask(0x46, 9, 1, OTHER) == b"\1"
    h.expect(REQ, 0x46, OTHER, 0x02, timeout=5000)

    # A node that is not there
    assert h.ask(0x13, 9, 2, 0x20, 0x02, 0x25, SEND) == b"\1"
    h.expect(REQ, 0x13, SEND, 0x01, timeout=10000)
    assert h.ask(0x62, 9) == b"\1" and h.ask(0x62, LIGHT) == b"\0"
    assert h.ask(0x61, 9, OTHER) == b"\x08"
    assert h.ask(0x60, 9) == b"\1"
    h.expect(REQ, 0x49, 0x81, 0, timeout=10000)
    # A length that is not true, and one that is too long
    assert h.ask(0x13, LIGHT, 9, 0x20, 0x02, 0x25, SEND) == b"\0"
    assert h.ask(0x13, LIGHT, 47, *[0] * 47, 0x25, SEND) == b"\0"

    # The primary controller of the light cannot leave
    assert h.ask(0x50, 0x82, OTHER) == b"\0"

    h.send(0x4B, 0xC1, REMOVE)
    h.expect(REQ, 0x4B, REMOVE, 0x01, 0)
    h.expect(REQ, 0x4B, REMOVE, 0x02, 0, timeout=LEARN_MS)
    h.expect(REQ, 0x4B, REMOVE, 0x03, LIGHT, timeout=10000)
    h.expect(REQ, 0x4B, REMOVE, 0x06, LIGHT, timeout=10000)
    h.send(0x4B, 0x05, 0)
    assert nodes(h) == {1}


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

    home = h.ask(0x20)
    assert h.ask(0x50, 0x84, OTHER) == b"\0"
    for stop in (True, False):
        assert h.ask(0x50, 0x81, OTHER) == b"\1"
        assert h.expect(REQ, 0x50) == bytes([OTHER, 0x01, 0, 0])
        assert h.ask(0x20) != home
        if stop:
            assert h.ask(0x50, 0x00, 0) == b"\1"
        else:
            assert h.expect(REQ, 0x50, timeout=30000) == bytes([OTHER, 0x07, 0, 0])
        # Nobody took it: back in its own
        assert h.ask(0x20) == home


def set_default(h):
    home = h.ask(0x20)
    h.send(0x42, OTHER)
    assert h.expect(REQ, 0x42, timeout=1000) == bytes([OTHER])
    assert h.ask(0x20)[:4] != home[:4]


host = Host(*sys.argv[1:])
for test in (start, identity, link, soft_reset, light, smart_start, roles, set_default):
    test(host)
    print(f"PASSED {test.__name__} at {host.now / 1000} s", flush=True)
host.close()
