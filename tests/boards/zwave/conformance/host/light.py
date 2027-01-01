# Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
# SPDX-License-Identifier: Apache-2.0
"""The light under test, and the network that the tester plays for it."""

import re
import time

import serial
from air import (
    ACK,
    EXPLORE,
    MASK_BYTES,
    MULTICAST,
    SINGLECAST,
    Fail,
    Frame,
    check,
)

HOME = 0xC1234560
OTHER_HOME = 0xD7654320
# NodeIDs: the controller, two repeaters, the light and one that is not there
CTL, REP, REP2, DUT, GONE = 1, 2, 3, 4, 9
NOP = b"\x00"
PROTOCOL = 0x01
(
    NIF,
    REQUEST_NIF,
    ASSIGN_ID,
    FIND_NODES,
    GET_NODES,
    RANGE_INFO,
    COMPLETE,
    PRESENTATION,
) = range(1, 9)
RETURN_ROUTE, SUC_ROUTE, NOP_POWER = 0x0C, 0x14, 0x18
SET_NWI, EXCLUDE_REQUEST, PRIORITY, SUC_PRIORITY = 0x22, 0x23, 0x24, 0x25
INCLUDED_NIF, PRIME, INCLUDE = 0x26, 0x27, 0x28
# Input codes of the light's buttons
BUTTON_LIGHT, BUTTON_NETWORK = 11, 2


def proto(cmd, *data):
    return bytes([PROTOCOL, cmd, *data])


def is_proto(cmd):
    return lambda f: f.payload[:2] == bytes([PROTOCOL, cmd])


class Light:
    """The light's shell, and what the tester does to it."""

    def __init__(self, port, air):
        self.air = air
        self.port = serial.Serial(port, 115200, timeout=0.02)
        self.home, self.node = 0, 0

    def shell(self, cmd, seconds=0.15):
        self.port.reset_input_buffer()
        self.port.write(cmd.encode() + b"\r")
        out, end = b"", time.monotonic() + seconds
        while time.monotonic() < end:
            out += self.port.read(4096)
        return out.decode(errors="replace")

    def press(self, code):
        self.shell(f"input report 1 {code} 1", 0.05)
        self.shell(f"input report 1 {code} 0", 0.05)

    def address(self):
        m = re.search(r"home ([0-9a-f]+) node (\d+)", self.shell("zwave info"))
        check(m, "the light's shell does not answer")
        return int(m[1], 16), int(m[2])

    def learn(self, on=True):
        self.air.mark()
        self.shell(f"zwave learn {'on' if on else 'off'}", 0.05)

    # Frames to and from it

    def frame(self, payload, src=CTL, **more):
        base = {"home": HOME, "ack": True, "seq": self.air.next_seq(), "dst": DUT}
        return Frame(src=src, payload=payload, **{**base, **more})

    def is_ack(self, f):
        return lambda a: a.type == ACK and a.src == f.dst and a.dst == f.src

    def send(self, payload, src=CTL, tries=3, **more):
        """A singlecast, sent until acknowledged; returns the ACK."""
        f = self.frame(payload, src, **more)
        for attempt in range(tries):
            self.air.send(f)
            try:
                return self.air.wait(self.is_ack(f), 0.12, "ACK")
            except Fail:
                if attempt == tries - 1:
                    raise

    def from_it(self, f):
        return f.src == DUT and f.type != ACK

    def ask(self, payload, want, timeout=1.0, what="answer", **more):
        """Send a command and wait for the answer."""
        self.send(payload, **more)
        return self.air.wait(lambda f: self.from_it(f) and want(f), timeout, what)

    def multicast(self, payload, me=DUT, **more):
        """A multicast to the light, or to the bits of @p me."""
        mask = bytearray(MASK_BYTES)
        if me:
            mask[(me - 1) // 8] = 1 << (me - 1) % 8
        f = self.frame(bytes(mask) + payload, **{"dst": MASK_BYTES, "ack": False, **more})
        f.type = MULTICAST
        return f

    def nwi_home(self):
        """The NWI HomeID of its DSK (5006 clause 4.3.2.33)."""
        groups = re.search(r"((?:\d{5}-){7}\d{5})", self.shell("zwave dsk"))
        check(groups, "no DSK")
        dsk = b"".join(int(g).to_bytes(2, "big") for g in groups[1].split("-"))
        return (int.from_bytes(dsk[8:12], "big") | 0xC0000000) & ~1

    def routed(self, route, src=CTL, dst=DUT, **more):
        """Send a routed frame."""
        f = self.frame(route.encode(self.air.ch3), src, dst=dst, routed=True, **more)
        return f, self.air.send(f)

    def explore(self, explore, src=CTL, dst=DUT, **more):
        f = self.frame(explore.encode(), src, dst=dst, type=EXPLORE, ack=False, **more)
        return f, self.air.send(f)

    # Networks

    def leave(self):
        """Exclude the light if it is in a network."""
        self.home, self.node = self.address()
        if self.node == 0:
            return
        self.learn(False)
        self.learn()
        self.air.wait(lambda f: f.src == self.node and f.type == SINGLECAST, 3, "NIF")
        self.send(proto(ASSIGN_ID, 0, 0, 0, 0, 0), home=self.home, dst=self.node)
        time.sleep(0.2)
        self.home, self.node = self.address()
        check(self.node == 0, "the light did not leave")

    def join(self, neighbours=(CTL,)):
        """Include the light directly and end as a controller without security does."""
        self.leave()
        self.air.nodes(CTL, REP, REP2)
        self.learn()
        nif = self.air.wait(lambda f: f.type == SINGLECAST and is_proto(NIF)(f), 3, "NIF")
        ids = proto(ASSIGN_ID, DUT, *HOME.to_bytes(4, "big"))
        self.send(ids, home=nif.home, dst=nif.src)
        self.send(NOP)
        info = self.range_test(neighbours)
        self.send(proto(SUC_ROUTE, CTL, 0, 0, 0, 0, 0, 0x10))
        # It ends learn mode by itself when no more comes
        time.sleep(0.3)
        self.home, self.node = self.address()
        check((self.home, self.node) == (HOME, DUT), "the light did not join")
        return info

    def range_test(self, nodes, wake_up=0, rate=2):
        mask = sum(1 << (n - 1) for n in nodes)
        rate = 3 if self.air.ch3 else rate
        self.ask(
            proto(FIND_NODES, 0x81, mask, wake_up, rate), is_proto(COMPLETE), 8, "Command Complete"
        )
        return self.ask(proto(GET_NODES), is_proto(RANGE_INFO), what="Range Info")

    def lifeline(self, *nodes):
        """Give group 1 to these nodes."""
        self.send(bytes([0x85, 0x04, 1]))
        self.send(bytes([0x85, 0x01, 1, *nodes]))

    def quiet(self, seconds=0.4):
        """Wait until nobody has sent anything for a while."""
        while True:
            try:
                self.air.wait(lambda f: True, seconds)
            except Fail:
                return
