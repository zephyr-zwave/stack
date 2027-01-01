# Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
# SPDX-License-Identifier: Apache-2.0
"""The air as the tester board hears it, and frames written from G.9959 and 5006."""

import errno
import re
import threading
import time
from dataclasses import dataclass, replace

import serial

R1, R2, R3 = 0, 1, 2
SINGLECAST, MULTICAST, ACK, EXPLORE, ROUTED = 1, 2, 3, 5, 8
BROADCAST = 0xFF
# zwave_radio_region of the driver
REGIONS = ["anz", "cn", "eu", "hk", "il", "in", "jp", "kr", "ru", "us"]
CH3 = ("jp", "kr")
ONE_CHANNEL = ("cn", "il", "in", "ru")
MASK_BYTES = 29
# Bytes of a frame that fit in a line to the tester
LINE_BYTES = 100


# The tester listens before it talks, and a channel in the air is at times busy.
BUSY_TRIES = 20
BUSY_WAIT = 0.05


class Busy(RuntimeError):
    """The channel was not free."""


class Fail(Exception):
    """A pass criterion that is not met."""


def check(ok, what):
    if not ok:
        raise Fail(what)


@dataclass
class Frame:
    """An MPDU, without its FCS."""

    home: int
    src: int
    dst: int
    payload: bytes = b""
    type: int = SINGLECAST
    ack: bool = False
    routed: bool = False
    low_power: bool = False
    speed_modified: bool = False
    seq: int = 1
    ch3: bool = False
    rate: int = R3
    beam: int = 0
    # Received ones only
    sent: bool = False  # an ACK of the tester
    end_us: int = 0
    channel: int = 0
    rssi: int = 0
    raw: bytes = b""

    def encode(self):
        fcs = 2 if self.rate == R3 else 1
        out = self.home.to_bytes(4, "big") + bytes([self.src])
        if self.ch3:
            kind = ROUTED if self.routed else self.type
            out += bytes([kind | self.low_power << 6 | self.ack << 7, self.beam << 4])
            tail = bytes([self.seq, self.dst]) + self.payload
        else:
            out += bytes(
                [
                    self.type
                    | self.speed_modified << 4
                    | self.low_power << 5
                    | self.ack << 6
                    | self.routed << 7,
                    self.seq & 15 | self.beam << 5,
                ]
            )
            tail = bytes([self.dst]) + self.payload
        return out + bytes([len(out) + 1 + len(tail) + fcs]) + tail

    @staticmethod
    def decode(raw, ch3, rate):
        fcs = 2 if rate == R3 else 1
        check(len(raw) >= 9 + ch3, f"too short a frame: {raw.hex()}")
        check(raw[7] == len(raw) + fcs, f"Length is not the frame's: {raw.hex()}")
        f = Frame(int.from_bytes(raw[:4], "big"), raw[4], raw[8 + ch3], raw[9 + ch3 :])
        f.type = raw[5] & 15
        f.ch3, f.rate, f.raw = ch3, rate, raw
        if ch3:
            f.low_power, f.ack = bool(raw[5] & 0x40), bool(raw[5] & 0x80)
            f.routed = f.type == ROUTED
            f.seq, f.beam = raw[8], raw[6] >> 4 & 7
            check(raw[5] & 0x30 == 0 and raw[6] & 0x8F == 0, f"reserved bits set: {raw.hex()}")
        else:
            f.speed_modified, f.low_power = bool(raw[5] & 0x10), bool(raw[5] & 0x20)
            f.ack, f.routed = bool(raw[5] & 0x40), bool(raw[5] & 0x80)
            f.seq, f.beam = raw[6] & 15, raw[6] >> 5 & 3
            check(raw[6] & 0x10 == 0, f"reserved bit set: {raw.hex()}")
        return f


@dataclass
class Route:
    """A routing header (5006 Tables 4.5 and 4.6) and what follows it."""

    repeaters: list
    hops: int = 0
    r_ack: bool = False
    r_err: bool = False
    reply: bool = False
    speed_modified: bool = False
    failed_hop: int = 0
    wake_up: int = 0
    ext: tuple = ()  # type and body
    payload: bytes = b""

    def encode(self, ch3):
        first = self.reply | self.r_ack << 1 | self.r_err << 2 | bool(self.ext) << 3
        first |= self.failed_hop << 4 if self.r_err else self.speed_modified << 4
        out = bytes([first, len(self.repeaters) << 4 | self.hops, *self.repeaters])
        if ch3:
            out += bytes([self.wake_up])
        if self.ext:
            out += bytes([len(self.ext[1]) << 4 | self.ext[0]]) + self.ext[1]
        return out + self.payload

    @staticmethod
    def decode(f):
        p = f.payload
        check(f.routed and len(p) > 2, f"no routing header: {f.raw.hex()}")
        count = p[1] >> 4
        r = Route(list(p[2 : 2 + count]), p[1] & 15)
        r.reply, r.r_ack, r.r_err = bool(p[0] & 1), bool(p[0] & 2), bool(p[0] & 4)
        if r.r_err:
            r.failed_hop = p[0] >> 4
        else:
            r.speed_modified = bool(p[0] & 0x10)
            check(p[0] & 0xE0 == 0, f"reserved bits set: {f.raw.hex()}")
        p, ext = p[2 + count :], p[0] & 8
        if f.ch3:
            r.wake_up, p = p[0], p[1:]
        if ext:
            size = p[0] >> 4
            r.ext, p = (p[0] & 15, p[1 : 1 + size]), p[1 + size :]
        r.payload = p
        return r


@dataclass
class Explore:
    """An Explore Frame's header (5006 Table 4.14) and what follows it."""

    cmd: int
    interval: int = 0
    ttl: int = 4
    count: int = 0
    repeaters: tuple = (0, 0, 0, 0)
    source_routed: bool = False
    reply: bool = False
    stop: bool = False
    payload: bytes = b""

    def encode(self):
        return (
            bytes(
                [
                    1 << 5 | self.cmd,
                    self.source_routed | self.reply << 1 | self.stop << 2,
                    self.interval,
                    self.ttl << 4 | self.count,
                    *self.repeaters,
                ]
            )
            + self.payload
        )

    @staticmethod
    def decode(f):
        p = f.payload
        check(f.type == EXPLORE and len(p) >= 8, f"no explore header: {f.raw.hex()}")
        check(p[0] >> 5 == 1, "Version is not 1")
        check(p[1] & 0xF8 == 0, "reserved bits set")
        e = Explore(p[0] & 31, p[2], p[3] >> 4, p[3] & 15, tuple(p[4:8]), payload=p[8:])
        e.source_routed, e.reply, e.stop = bool(p[1] & 1), bool(p[1] & 2), bool(p[1] & 4)
        return e


def fcs8(data):
    out = 0xFF
    for b in data:
        out ^= b
    return bytes([out])


def crc16(data):
    """CRC-16 of G.9959 clause 8.1.3.9."""
    crc = 0x1D0F
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = crc << 1 ^ (0x1021 if crc & 0x8000 else 0)
            crc &= 0xFFFF
    return crc.to_bytes(2, "big")


class Air:
    """The tester board."""

    def __init__(self, port, region, log=None):
        self.ch3 = region in CH3
        self.one_channel = region in ONE_CHANNEL
        self.log = log
        self.heard, self.answers = [], []
        self.bad = []
        self.news = threading.Condition()
        self.port = serial.Serial(port, 115200, timeout=0.02)
        self.seq = 0
        self.pos = 0
        self.beams = []
        threading.Thread(target=self._read, daemon=True).start()
        self.port.write(b"\r")
        time.sleep(0.2)
        self.run(f"region {REGIONS.index(region)}")
        self.run("power 0")

    def _read(self):
        text = b""
        while True:
            text += self.port.read(max(1, self.port.in_waiting))
            *lines, text = text.split(b"\n")
            for line in lines:
                self._line(line.decode(errors="replace").strip())

    def _line(self, line):
        with self.news:
            if m := re.search(r"([ra]) (\d+) (\d) (\d) (-?\d+) ([0-9a-f]+)$", line):
                raw = bytes.fromhex(m[6])
                try:
                    f = Frame.decode(raw, self.ch3, int(m[4]))
                except Fail as e:
                    self.bad.append(str(e))
                else:
                    f.sent, f.end_us = m[1] == "a", int(m[2])
                    f.channel, f.rssi = int(m[3]), int(m[5])
                    self.heard.append(f)
            elif m := re.search(r"beam (\d+) (\d+) (\d+) (\d+)$", line):
                self.beams.append(tuple(int(x) for x in m.groups()))
            elif m := re.search(r"= (-?\d+) (\d+)$", line):
                self.answers.append((int(m[1]), int(m[2])))
            elif "lost" in line:
                self.bad.append(line)
            if self.log and line:
                print(line, file=self.log, flush=True)
            self.news.notify_all()

    def run(self, cmd, timeout=6):
        """Run a command of the tester; return the time it ended, in µs."""
        with self.news:
            self.answers.clear()
            self.port.write(cmd.encode() + b"\r")
            check(self.news.wait_for(lambda: self.answers, timeout), f"no answer to {cmd}")
            ret, end = self.answers[0]
        if ret != 0:
            raise (Busy if ret == -errno.EBUSY else RuntimeError)(f"{cmd}: {ret}")
        return end

    def nodes(self, *ids, home=0):
        """Play these nodes: acknowledge what is for them."""
        self.run(f"nodes {home:08x} {bytes(ids).hex() or '-'}")

    def channel(self, rate):
        return 0 if self.one_channel or rate == R3 else 1

    def next_seq(self):
        self.seq = self.seq % 15 + 1
        return self.seq

    def send(self, f, channel=None):
        """Send a frame; what is heard from now on is new. Returns when it ended."""
        f = replace(f, ch3=self.ch3, rate=R3 if self.ch3 else f.rate)
        self.mark()
        channel = self.channel(f.rate) if channel is None else channel
        return self._frame("tx", channel, f.rate, f.encode())

    def raw(self, data, rate=R3, channel=None):
        """Send bytes that need not be a frame."""
        self.mark()
        channel = self.channel(rate) if channel is None else channel
        return self._frame("raw", channel, rate, data)

    def _frame(self, cmd, channel, rate, data):
        if len(data) > LINE_BYTES:
            self.run(f"part {data[:LINE_BYTES].hex()}")
            data = data[LINE_BYTES:]
        for _ in range(BUSY_TRIES - 1):
            try:
                return self.run(f"{cmd} {channel} {rate} {data.hex()}")
            except Busy:
                time.sleep(BUSY_WAIT)
        return self.run(f"{cmd} {channel} {rate} {data.hex()}")

    def hear(self, node, ms):
        """The stretches of beam to @p node in the next @p ms: (NodeID, hash, start, end)."""
        self.beams = []
        self.mark()
        self.run(f"hear {node} {ms}")
        return self.beams

    def mark(self):
        with self.news:
            self.pos = len(self.heard)

    def wait(self, want, timeout=1.0, what="frame"):
        """The next new frame that @p want accepts."""
        end = time.monotonic() + timeout
        with self.news:
            while True:
                while self.pos < len(self.heard):
                    f = self.heard[self.pos]
                    self.pos += 1
                    if not f.sent and want(f):
                        return f
                left = end - time.monotonic()
                check(left > 0, f"no {what}")
                self.news.wait(left)

    def none(self, want, seconds=0.3, what="frame"):
        """No new frame that @p want accepts comes for a while."""
        try:
            f = self.wait(want, seconds)
        except Fail:
            return
        raise Fail(f"unexpected {what}: {f.raw.hex()}")

    def all(self, want, seconds):
        """Every new frame that @p want accepts, for a while."""
        out = []
        end = time.monotonic() + seconds
        while (left := end - time.monotonic()) > 0:
            try:
                out.append(self.wait(want, left))
            except Fail:
                pass
        return out
