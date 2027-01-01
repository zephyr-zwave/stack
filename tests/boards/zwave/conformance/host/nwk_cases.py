# Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
# SPDX-License-Identifier: Apache-2.0
"""The cases of 5012, network layer, that concern an end node that is always listening.

Each names the pass criteria it checks by the clause of the case. The light is node 4; the tester
plays node 1, a controller, and nodes 2 and 3.
"""

import time
from dataclasses import replace

from air import ACK, BROADCAST, EXPLORE, R1, R2, R3, SINGLECAST, Explore, Route, check
from light import (
    ASSIGN_ID,
    BUTTON_LIGHT,
    COMPLETE,
    CTL,
    DUT,
    EXCLUDE_REQUEST,
    FIND_NODES,
    GET_NODES,
    GONE,
    HOME,
    INCLUDE,
    INCLUDED_NIF,
    NIF,
    NOP,
    NOP_POWER,
    OTHER_HOME,
    PRESENTATION,
    PRIME,
    PRIORITY,
    RANGE_INFO,
    REP,
    REP2,
    REQUEST_NIF,
    RETURN_ROUTE,
    SET_NWI,
    SUC_PRIORITY,
    SUC_ROUTE,
    is_proto,
    proto,
)

NORMAL, INCLUSION, RESULT = 0, 1, 2
AT_SOURCE = 0x0F
NO_RSSI = b"\x7f" * 4
WAKE_UP_1000MS = 0x40  # Destination Wake Up extension
FL_1000MS = 0x02
cases = []


def case(*names, only=None):
    """Register a case; @p only is "2ch" or "3ch"."""

    def add(run):
        cases.append((" ".join(names), run, only))
        return run

    return add


def is_routed(src, dst):
    return lambda f: f.routed and (f.src, f.dst) == (src, dst)


def is_explore(cmd):
    return lambda f: f.type == EXPLORE and f.payload[0] & 31 == cmd


# Routed frames


@case("3.2", "3.3", "3.5", "3.6", "repeating a routed frame")
def repeat_routed(light, air):
    for rate in (R1, R2, R3):
        for hops, repeaters in ((0, [DUT]), (0, [DUT, REP]), (1, [REP, DUT])):
            sent, _ = light.routed(Route(repeaters, hops, payload=NOP), dst=REP2, rate=rate)
            f = air.wait(is_routed(CTL, REP2), what="repeated frame")
            r = Route.decode(f)
            want = Route(repeaters, hops + 1, payload=NOP)
            check(r == want, f"repeated as {r}")
            check(f.rate == sent.rate or air.ch3, "another data rate")
            check((f.home, f.seq) == (HOME, sent.seq), "HomeID or Sequence number changed")
            check(not f.speed_modified and not f.low_power, "flags set")
            light.quiet()


@case("3.7", "3.8", "Routed ACK as destination")
def routed_ack(light, air):
    for repeaters in ([REP], [REP2, REP]):
        sent, _ = light.routed(Route(repeaters, len(repeaters), payload=NOP))
        f = air.wait(is_routed(DUT, CTL), what="Routed ACK")
        want = Route(repeaters, len(repeaters) - 1, r_ack=True, reply=True, ext=(1, NO_RSSI))
        check(Route.decode(f) == want, f"it is {Route.decode(f)}")
        check(f.seq == sent.seq, "Sequence number of its own")
        light.quiet()


@case("3.7", "3.8", "Routed ACK as repeater")
def repeat_routed_ack(light, air):
    for repeaters, hops, back, slot in (([DUT], 0, AT_SOURCE, 0), ([DUT, REP], 0, AT_SOURCE, 0)):
        light.routed(
            Route(repeaters, hops, r_ack=True, reply=True, ext=(1, NO_RSSI)), src=REP2, dst=CTL
        )
        f = air.wait(is_routed(REP2, CTL), what="repeated Routed ACK")
        r = Route.decode(f)
        check(r.hops == back and r.r_ack and r.reply and not r.r_err, f"it is {r}")
        check(r.ext[0] == 1 and len(r.ext[1]) == 4, "no Incoming Routed RSSI")
        rssi = int.from_bytes(r.ext[1][slot : slot + 1], signed=True)
        check(-100 < rssi < -20, f"RSSI {rssi}")
        rest = r.ext[1][:slot] + r.ext[1][slot + 1 :]
        check(rest == NO_RSSI[1:], "RSSI of another repeater changed")
        check(f.ack, "the first repeater requests no ACK")
        light.quiet()


@case("3.9", "3.10", "3.48", "3.49", "3.50", "last repeater to a sleeping node")
def repeat_to_sleeping(light, air):
    route = (
        Route([DUT], wake_up=FL_1000MS, payload=NOP)
        if air.ch3
        else Route([DUT], ext=(0, bytes([WAKE_UP_1000MS])), payload=NOP)
    )
    sent, end = light.routed(route, dst=REP2)
    ack = air.wait(light.is_ack(replace(sent, dst=DUT)), 0.2, "ACK before the beam")
    check(ack.end_us - end < 50000, "ACK too late")
    # G.9959 clauses 8.1.3.10 and 8.1.3.11: what the beam says, and its fragments
    beams = air.hear(REP2, 3500 if air.ch3 else 800)
    check(beams, "no beam")
    home_hash = 0xFF
    for byte in HOME.to_bytes(4, "big"):
        home_hash ^= byte
    check({b[:2] for b in beams} == {(REP2, home_hash)}, f"beam fields {beams[0][:2]}")
    if air.ch3:
        lengths = [(end - start) / 1000 for _, _, start, end in beams]
        periods = [(b[2] - a[2]) / 1000 for a, b in zip(beams, beams[1:], strict=False)]
        print(f"      {len(beams)} fragments, {lengths}, {periods} ms apart")
        check(len(beams) >= 15, f"{len(beams)} fragments")
        light.quiet()
        return
    f = air.wait(is_routed(CTL, REP2), 3, "frame after the beam")
    # From 5006 Table 4.33 and G.9959 clause 8.1.3.13
    check(1000000 < f.end_us - ack.end_us < 1250000, f"beam of {f.end_us - ack.end_us} us")
    check(Route.decode(f).hops == 1, "Hops")
    light.quiet()


@case("3.11", "3.12", "Routed Error")
def routed_error(light, air):
    light.routed(Route([DUT], payload=NOP), dst=GONE)
    tries = 0
    while True:
        f = air.wait(lambda f: f.routed, what="Routed Error")
        r = Route.decode(f)
        if f.dst != GONE:
            break
        tries += 1
    check(tries == 3, f"{tries} attempts")
    check((f.src, f.dst) == (GONE, CTL), "Source is not the node not reached")
    want = Route([DUT], AT_SOURCE, r_err=True, reply=True, failed_hop=0)
    check(r == want, f"it is {r}")
    check(f.ack, "no ACK requested")


# Explore Frames


@case("3.4", "3.13", "3.14", "3.48", "3.50.4-2", "repeating a Normal Explore Frame")
def repeat_explore(light, air):
    sent, _ = light.explore(Explore(NORMAL, 250, payload=NOP), dst=GONE, rate=R2)
    f = air.wait(is_explore(NORMAL), what="repeated Explore Frame")
    e = Explore.decode(f)
    check(e == Explore(NORMAL, 250, 3, 1, (DUT, 0, 0, 0), payload=NOP), f"it is {e}")
    check((f.src, f.dst, f.seq) == (CTL, GONE, sent.seq), "header changed")
    check(not f.routed, "routed bit")
    # Heard again from another repeater: once only
    again = Explore(NORMAL, 250, 3, 1, (REP, 0, 0, 0), payload=NOP)
    light.explore(again, dst=GONE, seq=sent.seq)
    air.none(is_explore(NORMAL), 0.6, "second repetition")
    # Stop, no TTL left
    for e in (
        Explore(NORMAL, 50, 4, 0, stop=True, payload=NOP),
        Explore(NORMAL, 50, 0, 4, (5, 6, 7, 8), payload=NOP),
    ):
        light.explore(e, dst=GONE)
        air.none(is_explore(NORMAL), 0.5, f"repetition of {e}")


@case("3.16", "3.50.4-4", "Search Result as destination")
def search_result(light, air):
    sent, _ = light.explore(Explore(NORMAL, 250, 3, 1, (REP, 0, 0, 0), payload=NOP))
    f = air.wait(is_explore(RESULT), 1.5, "Search Result")
    e = Explore.decode(f)
    check(e.reply and e.source_routed and e.stop, "Direction, Source Routed or Stop")
    check((e.ttl, e.count, e.repeaters[0]) == (3, 1, REP), f"it is {e}")
    check(e.payload == bytes([CTL, sent.seq, 0x31, REP, 0, 0, 0]), f"result {e.payload.hex()}")
    # 3.16.4-8 wants 250 in the first frame, but 5006 Table 4.20 sets it to 0
    check(e.interval == 0, f"interval {e.interval}")
    light.quiet()


@case("3.16", "3.48.4-7", "repeating a Search Result")
def repeat_result(light, air):
    result = bytes([CTL, 7, 0x31, DUT, 0, 0, 0])
    for ours in (True, False):
        repeaters = (DUT if ours else REP2, 0, 0, 0)
        e = Explore(RESULT, 0, 3, 1, repeaters, True, True, True, result)
        light.explore(e, src=REP, dst=CTL)
        if ours:
            e = Explore.decode(air.wait(is_explore(RESULT), what="repeated Search Result"))
            check((e.count, e.repeaters, e.payload) == (0, repeaters, result), f"it is {e}")
        else:
            air.none(is_explore(RESULT), 0.5, "repetition without being in the list")


@case("3.15", "3.41", "3.49.4-1", "3.49.4-2", "3.49.4-3", "Set NWI Mode")
def nwi_mode(light, air):
    request = Explore(INCLUSION, 50, payload=bytes(4) + proto(NIF, 0xDB, 0x9C, 1, 0x10, 0, 0x25))

    def asked(home):
        light.explore(request, src=0, dst=BROADCAST, home=home)

    def mode(*data):
        light.explore(Explore(NORMAL, 50, payload=proto(SET_NWI, *data)), dst=BROADCAST)
        air.wait(is_explore(NORMAL), what="repeated Set NWI Mode")

    mode(0, 0)
    asked(OTHER_HOME)
    air.none(is_explore(INCLUSION), 0.5, "repetition with NWI off")
    for data in ((1, 0), (1, 2)):
        mode(*data)
        asked(OTHER_HOME)
        f = air.wait(is_explore(INCLUSION), what="repeated Inclusion Request")
        e = Explore.decode(f)
        check((e.ttl, e.count, e.repeaters[0]) == (3, 1, DUT), f"it is {e}")
        check(e.payload == HOME.to_bytes(4, "big") + request.payload[4:], "Network HomeID")
        check((f.home, f.src, f.dst) == (OTHER_HOME, 0, BROADCAST), "header changed")
        # Routed frames of the node that joins, on its own HomeID
        light.routed(Route([DUT], payload=NOP), src=CTL, dst=0xEF, home=OTHER_HOME)
        air.wait(is_routed(CTL, 0xEF), what="routed frame on a foreign HomeID")
        light.quiet()
    mode(0, 0)
    asked(OTHER_HOME)
    air.none(is_explore(INCLUSION), 0.5, "repetition with NWI off again")
    light.routed(Route([DUT], payload=NOP), src=CTL, dst=0xEF, home=OTHER_HOME)
    air.none(is_routed(CTL, 0xEF), what="repetition on a foreign HomeID")


# Commands


def check_nif(p, ch3):
    """3.18.4-5 for a light."""
    check(p[2] == (0xC3 if ch3 else 0xDB), f"listening, routing, speed or version: {p.hex()}")
    check(p[3] & 0x6F == 0x0C and p[3] & 0x90 == 0x90, f"second byte of capabilities: {p.hex()}")
    check(p[4] == 1, "Speed Extension")
    check(p[5] == 0x10, "Generic Device Class")
    check(len(p[7:]) <= 35 and all(cc > 0x20 for cc in p[7:]), "Command Classes")


@case("3.17", "No Operation")
def nop(light, air):
    for rate in (R1, R2, R3):
        light.send(NOP, rate=rate)
        air.none(light.from_it, what="answer to a NOP")


@case("3.18", "3.19", "3.49.3-5", "Request Node Information Frame")
def request_nif(light, air):
    f = light.ask(proto(REQUEST_NIF), is_proto(NIF), what="NIF")
    check((f.dst, f.type) == (CTL, SINGLECAST), "no singlecast to who asked")
    check_nif(f.payload, air.ch3)
    air.send(light.multicast(proto(REQUEST_NIF)))
    air.none(light.from_it, 0.5, "answer to a multicast")


@case("3.20.4-5", "Assign IDs outside learn mode")
def assign_id_ignored(light, air):
    ids = proto(ASSIGN_ID, 77, 0xC0, 1, 2, 3)
    light.send(ids)
    air.none(light.from_it, what="answer")
    air.send(light.multicast(ids))
    check(light.address() == (HOME, DUT), "it took them")


@case("3.21", "3.22", "3.23", "3.24", "3.38", "neighbour discovery")
def neighbours(light, air):
    air.nodes(CTL, REP)
    light.send(proto(FIND_NODES, 0x81, 0b10000111, 0, 3 if air.ch3 else 2))
    found = []
    while True:
        f = air.wait(light.from_it, 2, "NOP Power or Command Complete")
        if is_proto(COMPLETE)(f):
            break
        check(is_proto(NOP_POWER)(f), f"it is {f.payload.hex()}")
        check(f.payload == proto(NOP_POWER, 0, 0), f"NOP Power {f.payload.hex()}")
        check(not f.routed and f.ack, "routed, or no ACK requested")
        check(f.rate == (R3 if air.ch3 else R2), "another data rate than asked for")
        found.append(f.dst)
    check(set(found) == {1, 2, 3, 8}, f"tried {found}")
    check(len(f.payload) == 3, "Command Complete")
    info = light.ask(proto(GET_NODES), is_proto(RANGE_INFO), what="Range Info").payload
    check(info[2] == len(info[3:]) or info[2] == len(info[3:]) - 1, "Bitmask Length")
    check(info[3] == 0b11 and not any(info[4:]), f"Range Info {info.hex()}")
    air.nodes(CTL, REP, REP2)
    # 3.21.4-10: no optional fields means 9.6 kbit/s
    light.send(proto(FIND_NODES, 1, 0b110))
    f = air.wait(is_proto(NOP_POWER), 1, "NOP Power")
    check(f.rate == (R3 if air.ch3 else R1), f"rate {f.rate} by default")
    air.wait(is_proto(COMPLETE), 3, "Command Complete")
    info = light.ask(proto(GET_NODES), is_proto(RANGE_INFO), what="Range Info").payload
    check(info[3] == 0b110, "the last test only")


@case("3.56", "3.57", "Find and Get Nodes in Range that must be ignored")
def find_nodes_ignored(light, air):
    for what in (
        proto(FIND_NODES, 0x81, 0, 0, 2),
        proto(FIND_NODES, 0x84, 1, 0, 2),
        proto(FIND_NODES, 0x81, 1, 0, 4),
    ):
        light.send(what)
        air.none(light.from_it, what=f"answer to {what.hex()}")
    for what in (proto(FIND_NODES, 0x81, 1, 0, 2), proto(GET_NODES)):
        air.send(light.multicast(what))
        air.none(light.from_it, what=f"answer to a multicast of {what.hex()}")
    light.send(proto(0x3F))
    air.none(light.from_it, what="answer to an unknown command")


@case("3.56.3-15", "beam to a sleeping node in neighbour discovery", only="2ch")
def find_sleeping(light, air):
    end = air.send(light.frame(proto(FIND_NODES, 0x81, 0b100, 1, 2)))
    f = air.wait(is_proto(NOP_POWER), 3, "NOP Power after the beam")
    check(f.end_us - end > 1000000, "no beam")
    air.wait(is_proto(COMPLETE), 3, "Command Complete")


@case("3.26", "3.27", "3.30", "3.31", "3.35", "3.60", "3.61", "3.64", "controller commands")
def controller_commands(light, air):
    for what in (
        proto(0x09, 0, 5, 0xD3, 0x9C, 1, 0x10, 1),  # Transfer Node Information
        proto(0x0A, 0, 5, 1, 7),  # Transfer Range Information
        proto(0x0D, 5, 0xD3, 0x9C, 1, 0x10, 1),  # New Node Registered
        proto(0x0E, 5, 1, 7),  # New Range Registered
        proto(0x0F, 2),  # Transfer New Primary Controller Complete
        proto(0x12, 1, 1),  # Set SUC
        proto(0x10),  # Automatic Controller Update Start
        proto(0x19, 1),  # Reserve Node IDs
        proto(0x1F, 0, 1, 7),  # Nodes Exist
    ):
        light.send(what)
        air.none(light.from_it, 0.2, f"answer to {what.hex()}")
    check(light.address() == (HOME, DUT), "its address changed")


@case("3.38.4-2", "3.38.4-6", "power of the ACK to a NOP Power")
def nop_power(light, air):
    air.run("power 0")

    def level(*data):
        got = [light.send(proto(NOP_POWER, *data)).rssi for _ in range(3)]
        return sum(got) / len(got)

    full = level(0, 0)
    for data, drop in (((0, 6), 6), ((0, 10), 10), ((0x60,), 6), ((0x32,), 10), ((0x55,), 0)):
        got = full - level(*data)
        check(abs(got - drop) <= 2.5, f"{bytes(data).hex()}: {got:.1f} dB less, not {drop}")


# Return routes


def report(light, air, want, timeout=6):
    """Switch the light by its button; the first frame of the report that @p want accepts."""
    air.mark()
    light.press(BUTTON_LIGHT)
    return air.wait(lambda f: f.src == DUT and want(f), timeout, "report")


def route_of(light, air):
    f = report(light, air, lambda f: f.type != ACK)
    out = Route.decode(f).repeaters if f.routed else []
    light.quiet(0.8)
    return out


@case("3.29", "3.37", "3.43", "3.44", "3.48", "return and priority routes")
def return_routes(light, air):
    for dst, assign, priority in (
        (REP, RETURN_ROUTE, PRIORITY),
        (CTL, SUC_ROUTE, SUC_PRIORITY),
    ):
        light.lifeline(dst)
        # Played by the tester: nobody answers directly
        air.nodes(GONE)
        light.send(proto(assign, dst, 0x01, REP2, 0, 0, 0, 0x10))
        light.send(proto(assign, dst, 0x11, 5, 0, 0, 0, 0x10))
        light.send(proto(priority, dst, 1))
        check(route_of(light, air) == [5], "not over the priority route")
        light.send(proto(priority, dst, 0))
        check(route_of(light, air) == [REP2], "not over the new priority route")
        light.send(proto(priority, dst, 3))
        check(route_of(light, air) == [REP2], "a route that does not exist changed the priority")
        # 3.43.3-13: the other route when this one fails
        air.mark()
        light.press(BUTTON_LIGHT)
        seen = air.all(lambda f: f.src == DUT and f.routed, 6)
        order = [Route.decode(f).repeaters for f in seen]
        check([REP2] in order and [5] in order, f"tried {order}")
        light.quiet(1)
        # Exactly as 3.43.2 and 3.44.2 send them: no more repeaters than there are
        light.send(proto(assign, dst, 0x21, 6, 0x20))
        light.send(proto(priority, dst, 2))
        check(route_of(light, air) == [6], "a short Assign Return Route was not stored")
        light.send(proto(assign, dst, 0x20, 0, 0, 0, 0, 0x10))
        air.nodes(CTL, REP, REP2)


@case("3.37.3-3", "Assign SUC Return Route to node 0 erases")
def erase_suc_routes(light, air):
    light.lifeline(CTL)
    air.nodes(GONE)
    for number in range(4):
        light.send(proto(SUC_ROUTE, CTL, number << 4 | 1, REP2, 0, 0, 0, 0x10))
    light.send(proto(SUC_ROUTE, CTL, 0x01, REP, 0, 0, 0, 0x10))
    light.send(proto(SUC_ROUTE, CTL, 0x11, REP2, 0, 0, 0, 0x10))
    for number in range(1, 4):
        light.send(proto(SUC_ROUTE, 0, number << 4, 0, 0, 0, 0, 0))
    air.mark()
    light.press(BUTTON_LIGHT)
    seen = air.all(lambda f: f.src == DUT and f.routed, 6)
    order = [Route.decode(f).repeaters for f in seen]
    check(order and all(r == [REP] for r in order), f"tried {order}")
    light.quiet(1)
    air.nodes(CTL, REP, REP2)


@case("3.11", "3.48.4-4", "3.50", "as the source: retries, route, explore")
def as_source(light, air):
    light.lifeline(CTL)
    for number in range(4):
        light.send(proto(SUC_ROUTE, 0, number << 4, 0, 0, 0, 0, 0))
    light.send(proto(SUC_ROUTE, CTL, 0x01, REP, 0, 0, 0, 0x10))
    air.nodes(REP)  # The controller does not hear, its repeater does
    air.mark()
    light.press(BUTTON_LIGHT)
    seen = air.all(lambda f: f.src == DUT and f.type != ACK, 6)
    routed = [f for f in seen if f.routed]
    explores = [f for f in seen if f.type == EXPLORE]
    check(routed, "its route was not used")
    # The repeater acknowledged, but no Routed ACK came: aNwkRoutedAckTimeout
    check(explores, "no Explore Frame in the end")
    e = Explore.decode(explores[0])
    check((e.cmd, e.interval, e.ttl, e.count, any(e.repeaters)) == (0, 250, 4, 0, False), f"{e}")
    check(not (e.reply or e.source_routed or e.stop), f"{e}")
    check(explores[0].dst == CTL and not explores[0].ack, "header of the Explore Frame")
    attempts = {(f.routed, f.seq) for f in seen if f.type != EXPLORE}
    # Direct at one or two rates, then its route
    check(
        len(attempts) >= (2 if air.ch3 else 3), f"{len(attempts)} attempts, then an Explore Frame"
    )
    # 3.50.3-16: what the search finds is used next
    air.nodes(REP2)
    air.mark()
    light.press(BUTTON_LIGHT)
    f = air.wait(is_explore(NORMAL), 6, "Explore Frame")
    result = bytes([DUT, f.seq, 0x31, REP2, 0, 0, 0])
    e = Explore(RESULT, 0, 3, 0, (REP2, 0, 0, 0), True, True, True, result)
    light.explore(e, src=CTL, dst=DUT)
    light.quiet(1)
    check(route_of(light, air) == [REP2], "the route found is not used")
    light.quiet(2)
    air.nodes(CTL, REP, REP2)


@case("3.7.4-6", "3.11", "as the source: Routed ACK and Routed Error")
def as_source_answers(light, air):
    light.send(proto(SUC_ROUTE, CTL, 0x01, REP, 0, 0, 0, 0x10))
    light.send(proto(SUC_PRIORITY, CTL, 0))
    air.nodes(REP)
    f = report(light, air, lambda f: f.routed)
    r = Route.decode(f)
    check((r.hops, r.r_ack, r.r_err, r.reply, r.ext) == (0, False, False, False, ()), f"{r}")
    light.routed(
        Route(r.repeaters, AT_SOURCE, r_ack=True, reply=True, ext=(1, b"\xd0\x7f\x7f\x7f")),
        dst=DUT,
        seq=f.seq,
    )
    air.none(lambda f: f.src == DUT and f.type != ACK, 1.5, "repetition after a Routed ACK")
    f = report(light, air, lambda f: f.routed)
    end = f.end_us
    light.routed(
        Route(r.repeaters, AT_SOURCE, r_err=True, reply=True, failed_hop=1), dst=DUT, seq=f.seq
    )
    f = air.wait(lambda f: f.src == DUT and f.type != ACK, what="next attempt after an error")
    check(f.end_us - end < 500000, "the Routed Error did not end the wait")
    light.quiet(2)
    air.nodes(CTL, REP, REP2)


# Learn mode; each leaves the light in the network HOME


@case("3.25.4-8", "3.46", "3.47", "3.52", "SmartStart requests")
def smart_start(light, air):
    light.leave()
    nwi = light.nwi_home()
    air.mark()
    prime = air.wait(lambda f: is_explore(INCLUSION)(f) and f.payload[13] == PRIME, 40, "Prime")
    ask = air.wait(is_explore(INCLUSION), 6, "Inclusion Request")
    for f, cmd in ((prime, PRIME), (ask, INCLUDE)):
        e = Explore.decode(f)
        check((f.home, f.src, f.dst) == (nwi, 0, BROADCAST), f"header {f}")
        check((e.ttl, e.count, any(e.repeaters)) == (4, 0, False), f"{e}")
        check(e.payload[:6] == bytes(4) + proto(cmd), f"command {e.payload.hex()}")
        check_nif(e.payload[4:], air.ch3)
    gap = (ask.end_us - prime.end_us) / 1e6
    check(3 <= gap <= 5, f"{gap} s between the two")
    # 3.25.4-8: no NIF in SmartStart learn mode
    air.send(light.frame(proto(PRESENTATION, 5), dst=BROADCAST, ack=False))
    air.none(is_proto(NIF), 1, "NIF in SmartStart learn mode")
    # 3.52.4-5: none during classic learn mode
    light.learn()
    seen = air.all(lambda f: is_explore(INCLUSION)(f) and f.payload[13] in (PRIME, INCLUDE), 4)
    check(not seen, "SmartStart request in classic learn mode")
    light.join()


@case("3.45", "3.52.4-7", "SmartStart Included Node Information")
def included_nif(light, air):
    nwi = light.nwi_home()
    air.mark()
    light.shell("kernel reboot cold", 0.05)
    f = air.wait(is_explore(INCLUSION), 10, "Included Node Information")
    e = Explore.decode(f)
    check(e.payload == bytes(4) + proto(INCLUDED_NIF, *nwi.to_bytes(4, "big")), f"{e}")
    check((f.home, f.src, f.dst) == (HOME, DUT, BROADCAST), "header")
    air.none(is_explore(INCLUSION), 6, "second Included Node Information")
    check(light.address() == (HOME, DUT), "network lost by a restart")


@case("3.18.3-2", "3.25", "3.49", "joining: NIF, Transfer Presentation, inclusion requests")
def joining(light, air):
    light.leave()
    presentation = light.frame(proto(PRESENTATION, 5), dst=BROADCAST, ack=False)
    air.send(presentation)
    air.none(is_proto(NIF), what="NIF outside learn mode")
    light.learn()
    f = air.wait(is_proto(NIF), 2, "NIF")
    check(f.dst == BROADCAST and not f.ack, "NIF not broadcast, or it wants an ACK")
    check(f.src in (0, 0xEF) and f.home >> 30 == 3, f"{f.home:08x} {f.src}")
    check_nif(f.payload, air.ch3)
    air.send(presentation)
    f = air.wait(is_proto(NIF), 1, "NIF after a Transfer Presentation")
    check(not f.ack, "it wants an ACK")
    # Exclusion only: not for a node without a network
    f = air.wait(is_explore(INCLUSION), 5, "Inclusion Request Explore Frame")
    e = Explore.decode(f)
    check(e.payload[:6] == bytes(4) + proto(NIF) and e.interval > 0 and e.ttl == 4, f"{e}")
    check((f.dst, f.ack) == (BROADCAST, True), "3.49.4-25: broadcast that requests an ACK")
    check_nif(e.payload[4:], air.ch3)
    light.learn(False)
    check(light.address()[1] == 0, "it joined something")
    light.join()


@case("3.15", "3.49.4-27", "joining over a repeater")
def join_routed(light, air):
    light.leave()
    air.nodes(CTL, REP, REP2)
    light.learn()
    ask = air.wait(is_explore(INCLUSION), 8, "Inclusion Request Explore Frame")
    ids = proto(ASSIGN_ID, DUT, *HOME.to_bytes(4, "big"))
    # As the repeater sends it, on the HomeID of the node that joins
    light.routed(Route([REP], 1, payload=ids), dst=ask.src, home=ask.home)
    f = air.wait(lambda f: f.routed and f.dst == CTL, what="Routed ACK to Assign IDs")
    check((f.home, f.src) == (HOME, ask.src), f"it comes from {f.home:08x} {f.src}")
    check(Route.decode(f).r_ack, "no Routed ACK")
    light.routed(Route([REP], 1, payload=NOP))
    f = air.wait(is_routed(DUT, CTL), what="Routed ACK with the new address")
    light.quiet()
    check(light.address() == (HOME, DUT), "it did not join")
    light.join()


@case("3.20.4-7", "3.20.4-8", "3.55", "Assign IDs in learn mode")
def assign_id(light, air):
    light.leave()

    def learn():
        light.learn(False)
        light.learn()
        return air.wait(is_proto(NIF), 2, "NIF").home

    home = learn()
    air.send(light.multicast(proto(ASSIGN_ID, 7, *HOME.to_bytes(4, "big")), home=home, me=0))
    for node in (0xE9, 0xFF):
        light.send(proto(ASSIGN_ID, node, *HOME.to_bytes(4, "big")), home=home, dst=0)
    time.sleep(0.2)
    check(light.address() == (home, 0), "it took bad ones")
    home = learn()
    light.send(proto(ASSIGN_ID, 0, *HOME.to_bytes(4, "big")), home=home, dst=0)
    time.sleep(0.2)
    # The HomeID given does not last: it is ready for SmartStart again, on the one of its DSK
    check(light.address()[1] == 0, "NodeID 0")
    home = learn()
    light.send(proto(ASSIGN_ID, 7, 0, 0, 0, 0), home=home, dst=0)
    time.sleep(0.2)
    home, node = light.address()
    check(node == 0 and home >> 30 == 3, f"HomeID 0: {home:08x} {node}")
    light.join()
    # 3.20.4-7: a node in a network changes its address only to leave
    light.learn()
    air.wait(is_proto(NIF), 2, "NIF")
    light.send(proto(ASSIGN_ID, 9, *OTHER_HOME.to_bytes(4, "big")))
    time.sleep(0.2)
    check(light.address() == (HOME, DUT), "it moved to another network")
    light.learn(False)


@case("3.25.4-5", "3.25.4-7", "3.42", "3.51", "leaving")
def leaving(light, air):
    light.learn(False)
    light.learn()
    f = air.wait(is_proto(NIF), 2, "NIF")
    check((f.src, f.dst, f.ack) == (DUT, BROADCAST, False), "NIF of a node that leaves")
    air.mark()
    air.send(light.frame(proto(PRESENTATION, 5), dst=BROADCAST, ack=False))
    air.none(is_proto(NIF), 0.5, "3.25.4-7: NIF while a controller adds nodes")
    air.send(light.frame(proto(PRESENTATION, 3), dst=BROADCAST, ack=False, home=OTHER_HOME))
    air.wait(is_proto(NIF), 1, "NIF to a controller of another network that removes nodes")
    f = air.wait(is_explore(NORMAL), 8, "Exclude Request")
    e = Explore.decode(f)
    check(f.dst == BROADCAST and e.payload[:2] == proto(EXCLUDE_REQUEST), f"{e}")
    check_nif(e.payload, air.ch3)
    # From a controller of another network, on its own HomeID or the node's
    light.send(proto(ASSIGN_ID, 0, 0, 0, 0, 0), dst=DUT)
    time.sleep(0.2)
    home, node = light.address()
    check(node == 0 and home >> 30 == 3 and home != HOME, f"left as {home:08x} {node}")
    light.join()


@case("3.51.4-10", "leaving by a controller of another network")
def leaving_foreign(light, air):
    light.learn()
    air.wait(is_proto(NIF), 2, "NIF")
    f = light.frame(proto(ASSIGN_ID, 0, 0, 0, 0, 0), home=OTHER_HOME)
    air.send(f)
    air.wait(light.is_ack(f), 0.2, "ACK on the other HomeID")
    time.sleep(0.2)
    check(light.address()[1] == 0, "it did not leave")
    light.join()
