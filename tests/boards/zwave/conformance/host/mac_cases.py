# Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
# SPDX-License-Identifier: Apache-2.0
"""The cases of 5011, PHY and MAC layer, that concern an end node that is always listening.

Not here: 3.2 to 3.5, which need a spectrum analyser, and those whose device under test is a
controller. The light is node 4; the tester plays node 1, a controller, and nodes 2 and 3.
"""

import time
from dataclasses import replace

from air import ACK, BROADCAST, R1, R2, R3, ROUTED, SINGLECAST, Explore, Route, check, crc16, fcs8
from light import (
    BUTTON_LIGHT,
    CTL,
    DUT,
    FIND_NODES,
    GONE,
    HOME,
    NIF,
    NOP,
    NOP_POWER,
    OTHER_HOME,
    REP,
    REP2,
    REQUEST_NIF,
    is_proto,
    proto,
)

MAX_MSDU = {R1: 54, R2: 54, R3: 158}  # aMacMaxMSDUSize, G.9959 Table 8-18
MAX_RETRIES = 2  # aMacMaxFrameRetries
cases = []


def case(*names, only=None):
    """Register a case; @p only is "2ch" or "3ch"."""

    def add(run):
        cases.append((" ".join(names), run, only))
        return run

    return add


def rates(air):
    return (R3,) if air.ch3 else (R1, R2, R3)


def channels(air, rate):
    return range(3) if air.ch3 else [air.channel(rate)]


def silent(light, air, what, seconds=0.12):
    """Nothing at all comes from the light."""
    air.none(lambda f: f.src == DUT, seconds, f"answer to {what}")


def check_ack(f, a):
    want = (f.home, DUT, f.src, b"", ACK, f.seq, f.rate)
    got = (a.home, a.src, a.dst, a.payload, a.type, a.seq, a.rate)
    check(got == want, f"ACK {a.raw.hex()}")
    check(not (a.ack or a.routed or a.speed_modified), f"flags of the ACK {a.raw.hex()}")


@case("3.6", "3.7", "3.12", "3.13", "3.23", "3.24", "3.34", "3.36", "3.37", "3.53", "ACK")
def ack(light, air):
    for rate in rates(air):
        for channel in channels(air, rate):
            for seq in (0, 1, 9, 15) if not air.ch3 else (0, 1, 15, 16, 255):
                for src in (CTL, REP):
                    f = light.frame(NOP, src, rate=rate, seq=seq, ch3=air.ch3)
                    air.send(f, channel)
                    a = air.wait(light.is_ack(f), 0.12, "ACK")
                    check_ack(f, a)
                    check(a.channel == channel and not a.low_power, "channel or Low Power")
    # 3.53.3-4: again with the same Sequence number
    f = light.frame(NOP, seq=5)
    for _ in range(3):
        air.send(f)
        air.wait(light.is_ack(f), 0.12, "ACK")


@case("3.14", "3.15", "no ACK requested")
def no_ack(light, air):
    for rate in rates(air):
        air.send(light.frame(NOP, rate=rate, ack=False))
        silent(light, air, "a frame that requests no ACK")
    # but it is received
    air.send(light.frame(proto(REQUEST_NIF), ack=False))
    air.wait(is_proto(NIF), 1, "NIF")


@case("3.8", "3.9", "3.16", "3.17", "3.39", "3.41", "3.44", "3.45", "multicast")
def multicast(light, air):
    for rate in rates(air):
        for want in (False, True):
            air.send(light.multicast(NOP, rate=rate, ack=want))
            silent(light, air, "a multicast")
    # A light has nothing to say to a multicast but its state: it switches
    for on in (True, False):
        state = bytes([0x25, 0x01, 0xFF * on])
        air.send(light.multicast(state))
        time.sleep(0.2)
        f = light.ask(b"\x25\x02", lambda f: f.payload[:2] == b"\x25\x03", what="report")
        check((f.payload[2] != 0) == on, "the multicast did not switch it")
    # Not to it: another node, or 8 nodes further
    for data in (bytes([29, 1 << 4, *[0] * 28]), bytes([1 << 5 | 29, 1 << 3, *[0] * 28])):
        f = light.frame(data[1:] + b"\x25\x01\xff", dst=data[0], ack=False)
        f.type = 2
        air.send(f)
        time.sleep(0.2)
        f = light.ask(b"\x25\x02", lambda f: f.payload[:2] == b"\x25\x03", what="report")
        check(f.payload[2] == 0, "a multicast for others switched it")
    # 3.44.2-8 to 10: 20 and 30 mask bytes, and one mask byte too many
    for count, extra in ((20, 0), (30, 0), (29, 1)):
        f = light.frame(bytes([0] * (count + extra)) + NOP, dst=count, ack=True)
        f.type = 2
        air.send(f)
        silent(light, air, f"a multicast with {count} mask bytes")
    light.send(NOP)


@case("3.21", "3.22", "3.46", "3.47", "wrong FCS")
def wrong_fcs(light, air):
    for rate in rates(air):
        good = crc16 if rate == R3 else fcs8
        for f in (light.frame(NOP, rate=rate), light.multicast(NOP, rate=rate)):
            f.ch3 = air.ch3
            data = f.encode()
            fcs = good(data)
            bad = {
                "wrong": bytes([fcs[0] ^ 0x5A]) + fcs[1:],
                "one bit": fcs[:-1] + bytes([fcs[-1] ^ 1]),
                "missing": b"",
                "zero": bytes(len(fcs)),
            }
            if f.type == SINGLECAST:
                air.raw(data + fcs, rate)
                air.wait(light.is_ack(f), 0.12, "ACK to a good frame sent the same way")
            if rate == R3:
                bad["short"] = fcs[:1]
            for what, end in bad.items():
                air.raw(data + end, rate)
                silent(light, air, f"FCS {what}")
    light.send(NOP)


@case("3.25", "another HomeID")
def home_id(light, air):
    for home in (OTHER_HOME, HOME ^ 1, HOME ^ 0x80000000):
        for f in (light.frame(NOP, home=home), light.multicast(NOP, home=home)):
            air.send(f)
            silent(light, air, f"HomeID {home:08x}")
    light.explore(Explore(0, 50, payload=NOP), home=OTHER_HOME)
    silent(light, air, "an Explore Frame of another network", 0.4)
    light.routed(Route([DUT], payload=NOP), dst=REP2, home=OTHER_HOME)
    silent(light, air, "a routed frame of another network", 0.4)


@case("3.26", "Source NodeID")
def source(light, air):
    for src in (0, 5, 77, 0xE8, 0xE9, 0xFF):
        f = light.frame(NOP, src)
        air.send(f)
        air.wait(light.is_ack(f), 0.12, f"ACK to source {src}")
        air.send(light.multicast(NOP, src=src))
        silent(light, air, "a multicast")


@case("3.27", "Routed bit", only="2ch")
def routed_bit(light, air):
    route = Route([DUT], payload=NOP)
    f = light.frame(route.encode(False))
    # 3.27.2-5: the same bytes without the bit are a singlecast, which nobody repeats
    air.send(light.frame(route.encode(False), dst=REP2))
    air.none(lambda f: f.dst == REP2 and f.type != ACK, what="repetition")
    air.send(f)
    air.wait(light.is_ack(f), 0.12, "ACK")
    air.none(lambda f: f.src != DUT, what="repetition")


@case("3.28", "3.29", "Low Power")
def low_power(light, air):
    for rate in rates(air):
        normal = light.send(NOP, rate=rate)
        check(not normal.low_power, "Low Power set in an ACK at full power")
        low = light.send(NOP, rate=rate, low_power=True)
        check(low.low_power, "Low Power not set in the ACK")
        check(normal.rssi - low.rssi >= 3, f"ACK at {low.rssi} dBm, not below {normal.rssi} dBm")
        air.send(light.multicast(NOP, rate=rate, low_power=True))
        silent(light, air, "a multicast")


@case("3.30", "Speed Modified", only="2ch")
def speed_modified(light, air):
    for rate in rates(air):
        f = light.frame(NOP, rate=rate, speed_modified=True)
        air.send(f)
        check(not air.wait(light.is_ack(f), 0.12, "ACK").speed_modified, "set in the ACK")
        air.send(light.multicast(NOP, rate=rate, speed_modified=True))
        silent(light, air, "a multicast")


@case("3.31", "3.32", "3.33", "Header Type")
def header_type(light, air):
    for kind in range(16):
        if kind == SINGLECAST or (air.ch3 and kind == ROUTED):
            continue
        for dst in (DUT, BROADCAST):
            f = light.frame(proto(REQUEST_NIF), dst=dst)
            f.type = kind
            air.send(f)
            silent(light, air, f"header type {kind} to {dst}")
        if kind != 2:
            f = light.multicast(proto(REQUEST_NIF))
            f.type = kind
            air.send(f)
            silent(light, air, f"a multicast with header type {kind}")
    light.send(NOP)


@case("3.35", "Header Type of routed frames", only="3ch")
def routed_header_type(light, air):
    route = Route([DUT], payload=NOP).encode(True)
    for kind in range(16):
        for dst in (REP2, BROADCAST):
            if kind in (0, SINGLECAST, ROUTED):
                continue
            f = light.frame(route, dst=dst)
            f.type = kind
            air.send(f)
            air.none(lambda f: f.type != ACK, 0.12, f"repetition with header type {kind}")
    light.routed(Route([DUT], payload=NOP), dst=BROADCAST)
    silent(light, air, "a routed broadcast", 0.3)


@case("3.38", "3.40", "Length, up to the longest")
def length(light, air):
    for rate in rates(air):
        for size in (1, 2, 20, MAX_MSDU[rate] - 1, MAX_MSDU[rate]):
            light.send(bytes(size), rate=rate)


@case("3.55", "3.56", "3.57", "3.58", "Length that is not the frame's")
def wrong_length(light, air):
    for rate in rates(air):
        good = crc16 if rate == R3 else fcs8
        for f in (light.frame(NOP, rate=rate), light.multicast(NOP, rate=rate)):
            f.ch3 = air.ch3
            data = f.encode()
            size = data[7]
            for told in (0, 1, 8, size - 1, size + 1, size + 9, 54, 64, 65, 170, 171, 255):
                if told == size:
                    continue
                bad = data[:7] + bytes([told]) + data[8:]
                air.raw(bad + good(bad), rate)
                silent(light, air, f"Length {told} instead of {size}")
        # Longer than allowed, with a Length that fits
        f = light.frame(bytes(MAX_MSDU[rate] + 2), rate=rate)
        f.ch3 = air.ch3
        data = f.encode()
        air.raw(data + good(data), rate)
        silent(light, air, "a frame that is too long")
        light.send(NOP, rate=rate)


@case("3.42", "3.43", "3.59", "3.60", "Destination NodeID")
def destination(light, air):
    for dst in (0, 1, 5, 0xE8, 0xE9, 0xF0, 0xFE, BROADCAST):
        air.send(light.frame(NOP, src=REP, dst=dst))
        silent(light, air, f"destination {dst}")
    # Reserved ones are not even handed up; a broadcast is
    for dst in (0xE9, 0xFE):
        air.send(light.frame(proto(REQUEST_NIF), dst=dst))
        silent(light, air, f"a request to {dst}", 0.4)


@case("3.18", "3.36.4-1", "3.37.4-1", "3.38.4-2", "retransmission as the source")
def retransmission(light, air):
    air.nodes()
    air.send(light.frame(proto(FIND_NODES, 0x81, 0b10, 0, 3 if air.ch3 else 2)))
    seen = air.all(lambda f: is_proto(NOP_POWER)(f) and f.src == DUT, 0.6)
    check(len(seen) == 1 + MAX_RETRIES, f"{len(seen)} transmissions")
    check(len({f.raw for f in seen}) == 1, "a retransmission differs")
    check(seen[0].raw[7] == len(seen[0].raw) + (2 if air.ch3 else 1), "Length")
    gaps = [b.end_us - a.end_us for a, b in zip(seen, seen[1:])]
    # The wait for the ACK, then a random delay of 10 to 40 ms and the frame itself
    check(all(10000 < g < 80000 for g in gaps), f"retransmitted after {gaps} us")
    check(gaps[0] != gaps[1], "no random delay")
    air.nodes(CTL, REP, REP2)
    light.quiet(1)


def give_ack(light, air, f, values):
    """Answer a frame at once, by no rule on when to transmit; nothing heard is skipped."""
    data = replace(light.frame(b""), ack=False, ch3=air.ch3, rate=f.rate, **values).encode()
    pos = air.pos
    air.raw(data + (crc16 if f.rate == R3 else fcs8)(data), f.rate, f.channel)
    air.pos = pos


@case("3.52", "3.53.3-2", "3.54", "ACK that does not fit, as the source")
def wrong_ack(light, air):
    ask = proto(FIND_NODES, 0x82, 0, 1 << (GONE - 1) % 8, 0, 3 if air.ch3 else 2)
    for what, more, tries in (
        ("a right ACK", {}, 1),
        ("another Sequence number", {"seq": 3}, 3),
        ("header type 4", {"type": 4}, 3),
        ("header type 1", {"type": 1}, 3),
        ("another source", {"src": REP}, 3),
        ("another destination", {"dst": REP2}, 3),
        ("to all", {"dst": BROADCAST}, 3),
        ("another HomeID", {"home": OTHER_HOME}, 3),
    ):
        light.send(ask)
        count = 0
        while True:
            f = air.wait(lambda f: f.src == DUT and f.type != ACK, 2, "NOP Power")
            if not is_proto(NOP_POWER)(f):
                break
            count += 1
            values = {"src": GONE, "dst": DUT, "home": HOME, "type": ACK, "seq": f.seq, **more}
            if "seq" in more:
                values["seq"] = f.seq % 15 + 1
            give_ack(light, air, f, values)
        check(count == tries, f"{what}: sent {count} times, not {tries}")
        light.quiet(0.2)


@case("3.53.4-1", "ACK with Sequence number 0, as the source", only="2ch")
def zero_ack(light, air):
    ask = proto(FIND_NODES, 0x82, 0, 1 << (GONE - 1) % 8, 0, 2)
    light.send(ask)
    f = air.wait(is_proto(NOP_POWER), 1, "NOP Power")
    give_ack(light, air, f, {"src": GONE, "dst": DUT, "seq": 0, "type": ACK})
    air.none(is_proto(NOP_POWER), 0.3, "retransmission")


@case("3.10", "3.11", "clear channel assessment")
def cca(light, air):
    light.lifeline(CTL)
    noisy = (0, 1)
    for channel in noisy:
        rate = R3 if air.ch3 or channel == 0 else R2
        if air.one_channel and channel != 0:
            continue
        air.mark()
        light.press(BUTTON_LIGHT)
        # Its report meets a channel that has just become busy
        air.run(f"noise {channel} {rate} 600")
        f = air.wait(lambda f: f.src == DUT and f.type != ACK, 3, "report after the noise")
        check(f.payload[:2] == b"\x25\x03", f"it is {f.payload.hex()}")
        light.quiet(0.5)
