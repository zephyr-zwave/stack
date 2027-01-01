# zwave

A Z-Wave stack for Zephyr, written from the Z-Wave Alliance specifications (2026A package) and
ITU-T G.9959. It is a Zephyr module laid out like the Zephyr tree (`include/zephyr/zwave`,
`subsys/zwave`, `drivers/zwave`, `boards`, `soc`, `dts`), so it can be upstreamed later.

## Workspace

On a fresh Ubuntu 24.04, follow [docs/getting_started.md](docs/getting_started.md). In short:

This repository is a west manifest, laid out like
[example-application](https://github.com/zephyrproject-rtos/example-application). For a new
workspace, with SSH access to the private repositories:

```
west init -m git@github.com:zephyr-zwave/stack.git --mr main <workspace>
cd <workspace>
west update
west blobs fetch hal_silabs
west build -b zgm230_rb4205b zwave/samples/zwave/light --sysbuild
```

In an existing Zephyr workspace, apps load it as an extra module:

```
west build -b zgm230_rb4205b <app> -- -DZEPHYR_EXTRA_MODULES=<path>/zwave
```

Twister needs it in the environment instead: `ZEPHYR_EXTRA_MODULES=<path>/zwave west twister ...`.

## Hardware

- `zgm230_rb4205b`: Silicon Labs BRD4205B (ZGM230SB27HGN) radio board on a WSTK mainboard. The
  `zgm230sb27hgn` SoC (`soc/silabs`, `dts/arm/silabs/xg23`) belongs in Zephyr's own Silicon Labs
  SoC files upstream. It needs hal_silabs with the ZGM23 device headers and the xG23 module RAIL
  libraries, which upstream hal_silabs does not have yet: `west.yml` takes it from the
  `zgm230s` branch of `zephyr-zwave/hal_silabs`, a private repository, which adds them from Simplicity
  SDK 2026.6.1.

## Support status

[docs/g9959.md](docs/g9959.md) lists the requirements of ITU-T G.9959 one by one, with the code and
the test of each; [docs/5006.md](docs/5006.md) those of 5006 chapters 4 and 6 for an end node;
[docs/5009.md](docs/5009.md) those of Long Range, radio and MAC;
[docs/5046.md](docs/5046.md) those of the light's command classes, security and device type; [docs/5023.md](docs/5023.md) the
commands of the Serial API. [docs/5011.md](docs/5011.md) and
[docs/5012.md](docs/5012.md) give the simulator test of each MAC and network layer test case.
[docs/certification.md](docs/certification.md) is the plan
for what certification still needs.

What the stack implements against the 2026A specification package and ITU-T G.9959. Status:
**Yes** done, **Partial** done with the gaps listed, **No** not started, **N/A** does not
apply. Hardware tests ran on two BRD4205B boards, in the EU region unless noted, one of them running Silicon
Labs' Serial API controller driven by zwave-js 15.34.1, and for routes on a third board with
Silicon Labs' end device demo.

### By specification

| Specification | Area | Status | Notes |
|---------------|------|--------|-------|
| ITU-T G.9959 clause 7, 5005, 5013 | PHY and frequency plans | Partial | Radio driver API and EFR32 (RAIL) driver, which also runs in simulation, on models of RAIL; R1, R2 and R3; all 10 frequency plans pass frames in simulation. On hardware too: 20 acknowledged frames each way between two boards on every channel and rate of ANZ, CN, HK, IL, KR and US, and commands of a light on EU, IN, RU and JP. The time from a received frame to its ACK, beams and power steps were measured on hardware. The 5013 test cases need RF equipment and were not run; `zwave_radio stream` and `count` are there for them. |
| ITU-T G.9959 clause 8, 5004, 5011 | MAC | Partial | Singlecast, multicast, broadcast, ACK, retransmission, LBT and random backoff, HomeID filtering, Explore MPDUs, channel configurations 1, 2 and 3 (3, for JP and KR, both on hardware); `CONFIG_ZWAVE_MAC_REGION_*` chooses the plan. Beams, 1000 ms and 250 ms: receiving (FLiRS nodes), and sending, on hardware too; fragmented beams in channel configuration 3, both ways (JP on hardware). The transmission rules of JP (ARIB STD-T108: a pause of 2 ms, 238 s on the air per channel and hour) and KR (listening for 5 ms, a pause of 50 ms) are applied by the driver; the timing of both was measured on hardware, on JP frequencies; an acknowledged frame takes 4 ms more on KR than elsewhere. A busy channel is tested in simulation; in channel configuration 3 a frame then takes another channel. Each 5011 test case that needs no RF equipment has a simulator test ([docs/5011.md](docs/5011.md)). |
| ITU-T G.9959 clause 10 | SAR (Transport Service) | Partial | As the Transport Service Command Class, below. Datagrams of up to 117 bytes, not 1350, and no sending of segmented multicasts: nothing needs them. |
| 5006 chapter 4, 5012 | Classic network layer | Partial | End nodes and controllers; see the network layer table, and [docs/5006.md](docs/5006.md) for each clause. Some of the 5012 test cases ran on boards, with `tests/boards/zwave/conformance`; [docs/5012.md](docs/5012.md) has the simulator test of each. |
| 5009, 5007, 5010 | Z-Wave Long Range PHY and MAC | Partial | Radio and MAC for the US and Europe, in simulation, with tests after the 5007 cases, and between two boards: frames with ACK, both channels, beams, dynamic power. The European duty cycle and power limit (EN 300 220) are applied; its measurements and 5010 need RF equipment. [docs/5009.md](docs/5009.md) has each requirement. |
| 5006 chapter 6, 5008 | Z-Wave Long Range network layer | Partial | Always listening and FLiRS (1000 ms) end nodes: SmartStart in both networks at once, S2, exclusion, in simulation after the 5008 cases. A controller runs both networks at once: SmartStart, exclusion, failed nodes, also in simulation after the 5008 cases. On hardware the light works with Silicon Labs' controller and with this one, on the US and European plans, and this controller also with Silicon Labs' end node on the US plan. A FLiRS door lock works with this controller and zwave-js on the European plan, asleep (release build too). In Europe the duty cycle allows bursts of some 35 commands to sleeping nodes. [docs/5006.md](docs/5006.md) has each requirement. |
| 5046 chapters 2 to 6 | Command classes | Partial | 23 of 137 in part or in full, the No Operation and Z-Wave Protocol classes included; see the command class table. |
| 5046 chapter 7 | Z-Wave Plus v2 device types | Partial | Binary Switch, always listening (`samples/zwave/light`) or battery powered (`samples/zwave/siren`), Door Lock (`samples/zwave/door_lock`), with S2 Access Control or S0, and Notification Sensor, a sleeping door sensor (`samples/zwave/door_sensor`). Every command class Z-Wave Plus v2 requires is there, some in part. |
| 5046 clauses 4.2.5 to 4.2.7 | Security | Partial | S2 version 2 and S0 for a joining node; see the security table. |
| 5044, 5043 | SmartStart QR code, provisioning information | Partial | QR code version 1 with the ProductType, ProductID and, with Long Range, Supported Protocols TLVs; none of the other 5043 types. |
| 5023 | Host API (Serial API) | Partial | Every command for a static controller, Long Range and 16-bit NodeIDs included (`samples/zwave/serial_api`), firmware updates by the host included; [docs/5023.md](docs/5023.md) lists each, and what was left out: raw backups, bridge and end node commands. Tested with zwave-js on hardware, also over a route. |
| 5032, 5037, 5042 | Registries | Yes | Lifeline commands, icon types and indicator IDs come from them. |

### Network layer (5006 chapter 4)

The controller (`CONFIG_ZWAVE_NWK_CONTROLLER`) is tested in simulation, and on hardware between three
boards, with our light, our controller and Silicon Labs' node as the others. The table names what was
tried in simulation only.

| Feature | End node | Controller |
|---------|----------|------------|
| Classic inclusion and exclusion | Yes (learn mode) | Yes, also excluding nodes of other networks; joins and leaves networks itself (learn mode) |
| SmartStart inclusion, Included Node Information | Yes | Yes, also over a repeater |
| Network Wide Inclusion and Exclusion, Set NWI Mode, Exclude Request | Yes: joins and leaves over repeaters, on hardware too, with Silicon Labs' controller and repeater, and repeats for others | Yes, on hardware too |
| Node Information, Request Node Information | Yes | Yes |
| Neighbour discovery: Find and Get Nodes in Range, NOP Power, Range Info, Command Complete | Yes | Yes, at inclusion and on request, for always listening and FLiRS nodes; bad links are not measured |
| Return routes: Assign Return Route | Yes | Yes; deleting them assigns empty ones, as 5006 describes no other way |
| Priority and SUC return routes | Yes, on hardware too | Yes |
| Routed frames: sending, repeating, Routed ACK with the RSSI at each repeater | Yes | Yes: a priority route, the last working route, direct range, then the shortest ones over the known neighbours |
| Routed Error, silent ACK | Yes | Yes |
| Explore frames | Yes: Normal, Inclusion Request and Search Result, repeating, and finding a route when all others fail. Repeating is tested on hardware too, finding a route in simulation only. FLiRS nodes do not repeat | Repeats and answers them, and takes Inclusion Requests |
| Lost, Accept Lost | Passes Lost on to the SUC, in simulation only; 5006 forbids sending it | Answers it as the SUC, or passes it on |
| Falling back from 100 to 40 kbit/s, for each node and route (not required) | Yes; simulation only | Yes; simulation only |
| Network Layer Security (covered commands only S2 encrypted) | Yes | Yes, with a host that encrypts; simulation only |
| Keeping HomeID, NodeID and return routes across reboots | Yes | HomeID, node list, neighbours, roles and priority routes |
| Forming a network, node list, removing and replacing failed nodes | N/A | Yes |
| Routing table | N/A | Yes |
| SUC and SIS, inclusion controller, primary shift, controller replication, network updates | N/A | Yes; an update always sends the whole node list. A new primary controller for a SIS that lost its own: simulation only |
| Frequently listening (FLiRS) nodes: sleep, wake-up beam detection | Yes; waking others too, also as the last repeater of a route | Waking them: yes. It never sleeps itself |
| Sleeping nodes that wake up by themselves (Wake Up) | Yes, with the radio off in between (`samples/zwave/door_sensor`), on hardware too | A host holds back frames until the node wakes (zwave-js, on hardware too) |

### Security (5046 clauses 4.2.5 to 4.2.7)

| Feature | Status | Notes |
|---------|--------|-------|
| S2 bootstrapping, joining node: S2 Unauthenticated, Authenticated, Access Control | Yes | DSK PIN or QR code; the KEX checks, timeouts and KEX Fail of 4.2.6.6.5, also for commands at the wrong class. |
| S2 bootstrapping, including node | No | |
| S2 singlecast encapsulation (SPAN) | Yes | |
| S2 Multicast | Partial | Receiving, with MPAN, MGRP and MOS; no sending, which an end node does not need. |
| Network Layer Security (S2 version 2) | Partial | NLS State Get, Set and Report and the covered network commands; no NLS Node List, which the SIS answers. Tested in simulation only: zwave-js 15.34 has no NLS. |
| Client-Side Authentication | N/A | For devices without a DSK label; the light has one. |
| SmartStart | Yes | Learn mode, retries after a failed S2 bootstrapping, QR code string. |
| Security 0, joining node | Yes | `CONFIG_ZWAVE_APP_S0`, on for the door lock only; see below. |
| Security 0, including node | No | |

The cryptography comes from Zephyr's PSA Crypto API.

Security 0 (`COMMAND_CLASS_SECURITY`, 0x98) is mandatory for the Door Lock Device Type (5046
clause 7.3.5.1), so the lock has it; the light and the siren do not need it. The commands, timers
and rules come from 5046 clause 4.2.5, the cryptography from SDS10865. The node accepts S0 only
from a controller that does not start S2, and never with SmartStart. S0 sends its network key
under a well-known key, so anyone listening during the inclusion learns it: prefer S2. It was
tested in simulation and on hardware against zwave-js. The specifications have no test vectors
for it, and the certification tests have not been run.

### Leaving out what a node does not need

An end node has no controller code: `CONFIG_ZWAVE_NWK_CONTROLLER` is off by default, and only the
Serial API controller sets it. It takes 11 KB of flash. The other options
that decide the size are `CONFIG_ZWAVE_SERIAL_API`, `CONFIG_ZWAVE_APP_S2`, `CONFIG_ZWAVE_APP_S0`
and one per optional command class.

### Release and debug builds

The light, siren, door lock, door sensor and Serial API controller samples build as a release: no shell,
logging, console or bootloader messages. The battery powered ones then use deep sleep (EM2).
Adding `debug.conf` turns the shell, logging and console on:

```
west build -b zgm230_rb4205b zwave/samples/zwave/light --sysbuild -- -Dlight_EXTRA_CONF_FILE=../common/debug.conf
west build -b zgm230_rb4205b zwave/samples/zwave/serial_api -- -DEXTRA_CONF_FILE=debug.conf
```

The controller logs over RTT, as its UART belongs to the host. A release does not show the DSK
or the QR code: run the debug build first and note them down. The node keeps its key when the
release is flashed over it. The radio and `samples/zwave/shell` samples are shells, so they have
no release build.

The release is the reference for size, in bytes on `zgm230_rb4205b`, without the bootloader:

| Sample | Release flash | Release RAM | Debug flash | Debug RAM |
|--------|---------------|-------------|-------------|-----------|
| Light | 146,908 | 38,368 | 199,676 | 45,736 |
| Siren | 161,228 | 39,320 | 204,488 | 46,216 |
| Door lock | 164,000 | 39,976 | 207,684 | 46,872 |
| Serial API controller | 155,456 | 41,314 | 170,548 | 45,026 |

With MCUboot an application can have up to 221,034 bytes. The bootloader has 24 kB of the flash and
uses 23,952 bytes, thanks to link-time optimization and the options in the samples'
`sysbuild/mcuboot.conf`: a sample that adds MCUboot needs these too. MCUboot and the partitions
cannot be changed by a firmware update over Z-Wave, only by programming the chip.

### Command classes (5046, versions from the `zwave_5030_1.xml` registry)

"Spec" is the latest version defined, "Supported" the version the stack implements.

| ID | Command Class | Spec | Supported | Status | Notes |
|----|---------------|------|-----------|--------|-------|
| 0x00 | No Operation | v1 | v1 | Yes |  |
| 0x01 | Z-Wave Protocol | v1 | v1 | Partial | End node network commands; see the network layer table |
| 0x02 | Zensor Net | v1 | — | No |  |
| 0x04 | Z-Wave Long Range | v1 | v1 | Partial | Network commands of end nodes and controllers, in builds for the US and Europe; see [docs/5006.md](docs/5006.md) |
| 0x20 | Basic | v2 | v2 | Yes | Required for both device types. Mapped to Binary Switch or Door Lock; never in the NIF |
| 0x21 | Controller Replication | v1 | — | No |  |
| 0x22 | Application Status | v1 | — | No |  |
| 0x23 | Z/IP | v4 | — | No |  |
| 0x24 | Security Panel Mode | v1 | — | No |  |
| 0x25 | Switch Binary | v2 | v2 | Yes | Required for the Binary Switch device type. Instant changes; Duration ignored |
| 0x26 | Switch Multilevel | v4 | — | No |  |
| 0x27 | Switch All | v1 | — | No |  |
| 0x28 | Switch Toggle Binary | v1 | — | No | Spec: deprecated. |
| 0x29 | Switch Toggle Multilevel | v1 | — | No | Spec: deprecated. |
| 0x2A | Chimney Fan | v1 | — | No |  |
| 0x2B | Scene Activation | v1 | — | No |  |
| 0x2C | Scene Actuator Conf | v1 | — | No |  |
| 0x2D | Scene Controller Conf | v1 | — | No |  |
| 0x2E | Security Panel Zone | v1 | — | No |  |
| 0x2F | Security Panel Zone Sensor | v1 | — | No |  |
| 0x30 | Sensor Binary | v2 | — | No | Spec: deprecated. |
| 0x31 | Sensor Multilevel | v11 | — | No |  |
| 0x32 | Meter | v6 | — | No |  |
| 0x33 | Switch Color | v3 | — | No |  |
| 0x34 | Network Management Inclusion | v4 | — | No |  |
| 0x35 | Meter Pulse | v1 | — | No | Spec: deprecated. |
| 0x36 | Basic Tariff Info | v1 | — | No |  |
| 0x37 | HRV Status | v1 | — | No |  |
| 0x38 | Thermostat Heating | v1 | — | No |  |
| 0x39 | HRV Control | v1 | — | No |  |
| 0x3A | DCP Config | v1 | — | No |  |
| 0x3B | DCP Monitor | v1 | — | No |  |
| 0x3C | Meter Table Config | v1 | — | No |  |
| 0x3D | Meter Table Monitor | v3 | — | No |  |
| 0x3E | Meter Table Push | v1 | — | No |  |
| 0x3F | Prepayment | v1 | — | No |  |
| 0x40 | Thermostat Mode | v3 | — | No |  |
| 0x41 | Prepayment Encapsulation | v1 | — | No |  |
| 0x42 | Thermostat Operating State | v2 | — | No |  |
| 0x43 | Thermostat Setpoint | v3 | — | No |  |
| 0x44 | Thermostat Fan Mode | v5 | — | No |  |
| 0x45 | Thermostat Fan State | v2 | — | No |  |
| 0x46 | Climate Control Schedule | v1 | — | No | Spec: deprecated. |
| 0x47 | Thermostat Setback | v1 | — | No |  |
| 0x48 | Rate Table Config | v1 | — | No |  |
| 0x49 | Rate Table Monitor | v1 | — | No |  |
| 0x4A | Tariff Config | v1 | — | No |  |
| 0x4B | Tariff Table Monitor | v1 | — | No |  |
| 0x4C | Door Lock Logging | v1 | — | No |  |
| 0x4D | Network Management Basic | v2 | — | No |  |
| 0x4E | Schedule Entry Lock | v4 | — | No |  |
| 0x4F | Z/IP 6LoWPAN | v1 | — | No |  |
| 0x50 | Basic Window Covering | v1 | — | No | Spec: obsoleted. |
| 0x51 | Mtp Window Covering | v1 | — | No | Spec: obsoleted. |
| 0x52 | Network Management Proxy | v4 | — | No |  |
| 0x53 | Schedule | v4 | — | No |  |
| 0x54 | Network Management Primary | v1 | — | No |  |
| 0x55 | Transport Service | v2 | v2 | Yes | **Required for Z-Wave Plus v2.** Up to 117-byte datagrams; no sending of segmented multicasts |
| 0x56 | CRC 16 Encap | v1 | — | No |  |
| 0x57 | Application Capability | v1 | — | No | Spec: obsoleted. |
| 0x58 | Z/IP ND | v2 | — | No |  |
| 0x59 | Association Group Info | v3 | v3 | Yes | **Required for Z-Wave Plus v2.** Lifeline group only |
| 0x5A | Device Reset Locally | v1 | v1 | Yes | **Required for Z-Wave Plus v2.** |
| 0x5B | Central Scene | v3 | — | No |  |
| 0x5C | IP Association | v1 | — | No |  |
| 0x5D | Antitheft | v3 | — | No | Spec: deprecated. |
| 0x5E | Z-Wave Plus Info | v2 | v2 | Yes | **Required for Z-Wave Plus v2.** |
| 0x5F | Z/IP Gateway | v1 | — | No |  |
| 0x60 | Multi Channel | v4 | — | Partial | No End Points; only sends Multi Channel encapsulation to End Point Lifeline destinations |
| 0x61 | Z/IP Portal | v1 | — | No |  |
| 0x62 | Door Lock | v4 | v4 | Yes | Required for the Door Lock device type. A bolt in constant operation: no timed operation, handles, door or latch sensor. Only with S2 Access Control |
| 0x63 | User Code | v2 | — | No |  |
| 0x64 | Humidity Control Setpoint | v2 | — | No |  |
| 0x65 | DMX | v1 | — | No |  |
| 0x66 | Barrier Operator | v1 | — | No |  |
| 0x67 | Network Management Installation Maintenance | v4 | — | No |  |
| 0x68 | Z/IP Naming | v1 | — | No |  |
| 0x69 | Mailbox | v2 | — | No |  |
| 0x6A | Window Covering | v1 | — | No |  |
| 0x6B | Irrigation | v1 | — | No |  |
| 0x6C | Supervision | v2 | v2 | Yes | **Required for Z-Wave Plus v2.** Commands complete at once: never WORKING. Lifeline reports are supervised with S2, not to End Points nor with S0 |
| 0x6D | Humidity Control Mode | v2 | — | No |  |
| 0x6E | Humidity Control Operating State | v1 | — | No |  |
| 0x6F | Entry Control | v1 | — | No |  |
| 0x70 | Configuration | v4 | — | No |  |
| 0x71 | Notification | v8 | v8 | Partial | Access Control only: door open and closed, pushed to the Lifeline. In the door sensor |
| 0x72 | Manufacturer Specific | v2 | v2 | Yes | **Required for Z-Wave Plus v2.** Device Specific Report: serial number from hwinfo |
| 0x73 | Powerlevel | v1 | v1 | Partial | **Required for Z-Wave Plus v2.** Test frames go out at the level asked for; Powerlevel Set is reported but does not lower the radio power, which 5046 allows |
| 0x74 | Inclusion Controller | v1 | — | No |  |
| 0x75 | Protection | v2 | — | No |  |
| 0x76 | Lock | v1 | — | No | Spec: deprecated. |
| 0x77 | Node Naming | v1 | — | No |  |
| 0x78 | Node Provisioning | v1 | — | No |  |
| 0x79 | Sound Switch | v2 | — | No |  |
| 0x7A | Firmware Update Meta Data | v8 | v8 | Yes | **Required for Z-Wave Plus v2.** With MCUboot; one firmware target, one report per Get, no resuming, no reading the firmware back |
| 0x7B | Grouping Name | v1 | — | No | Spec: deprecated. |
| 0x7C | Remote Association Activate | v1 | — | No | Spec: obsoleted. |
| 0x7D | Remote Association | v1 | — | No | Spec: obsoleted. |
| 0x7E | Antitheft Unlock | v1 | — | No |  |
| 0x80 | Battery | v3 | v3 | Yes | Required for battery powered nodes. Primary battery; health unknown |
| 0x81 | Clock | v1 | — | No | Spec: deprecated. |
| 0x82 | Hail | v1 | — | No | Spec: obsoleted. |
| 0x83 | User Credential | v2 | — | No |  |
| 0x84 | Wake Up | v3 | v3 | Yes | Required for sleeping nodes that are not FLiRS. No Wake Up on Demand. Without a destination or SUC nothing is told |
| 0x85 | Association | v4 | v2 | Yes | **Required for Z-Wave Plus v2.** Lifeline group, 5 destinations by default |
| 0x86 | Version | v4 | v3 | Yes | **Required for Z-Wave Plus v2.** |
| 0x87 | Indicator | v4 | v3 | Partial | **Required for Z-Wave Plus v2.** Identify indicator (0x50) only |
| 0x88 | Proprietary | v1 | — | No | Spec: obsoleted. |
| 0x89 | Language | v1 | — | No |  |
| 0x8A | Time | v3 | — | No |  |
| 0x8B | Time Parameters | v1 | — | No |  |
| 0x8C | Geographic Location | v2 | — | No |  |
| 0x8E | Multi Channel Association | v5 | v3 | Yes | **Required for Z-Wave Plus v2.** Lifeline group |
| 0x8F | Multi Command | v1 | — | No |  |
| 0x90 | Energy Production | v1 | — | No |  |
| 0x91 | Manufacturer Proprietary | v1 | — | No |  |
| 0x92 | Screen Meta Data | v2 | — | No |  |
| 0x93 | Screen Attributes | v2 | — | No |  |
| 0x94 | Simple AV Control | v4 | — | No |  |
| 0x95 | AV Content Directory Meta Data | v1 | — | No |  |
| 0x96 | AV Renderer Status | v1 | — | No |  |
| 0x97 | AV Content Search Meta Data | v1 | — | No |  |
| 0x98 | Security 0 | v1 | v1 | Partial | Joining node only; on in the door lock |
| 0x99 | AV Tagging Meta Data | v1 | — | No |  |
| 0x9A | IP Configuration | v1 | — | No | Spec: obsoleted. |
| 0x9B | Association Command Configuration | v1 | — | No |  |
| 0x9C | Sensor Alarm | v1 | — | No |  |
| 0x9D | Silence Alarm | v1 | — | No |  |
| 0x9E | Sensor Configuration | v1 | — | No | Spec: obsoleted. |
| 0x9F | Security 2 | v2 | v2 | Partial | **Required for Z-Wave Plus v2.** Joining node only; see the security table |
| 0xA0 | IR Repeater | v1 | — | No |  |
| 0xA1 | Authentication | v1 | — | No |  |
| 0xA2 | Authentication Media Write | v1 | — | No |  |
| 0xA3 | Generic Schedule | v1 | — | No |  |
| 0xA4 | Active Schedule | v1 | — | No |  |
| 0xEF | Mark | v1 |  | N/A | A list separator, not a command class |
| 0xF0 | Non Interoperable | v1 | — | No |  |

## Tests

The tests run on a simulated board, `efr32zg23_bsim`, with
[BabbleSim](https://babblesim.github.io). Each simulated device is a program with the whole
stack and the EFR32 radio driver, on top of models of the RAIL library
(`ext_rail_hw_models`). The devices send and receive through a sub-GHz phy
(`ext_SubG_phy_v1`), with a channel and a Z-Wave modem model
(`ext_SubG_channel_multiatt`, `ext_SubG_modem_ZWave_simple`). `west.yml` lists these private
repositories in the `babblesim` group, which is off by default:

```
west config manifest.group-filter -- +babblesim
west update
```

They run on x86-64 Linux, as 32-bit programs, as BabbleSim is. Besides what Zephyr needs, the host
needs `g++-multilib`, and Node.js 22 with zwave-js for the Serial API tests. From the workspace
root, build BabbleSim once, and again when one of its components changes; then run the tests:

```
export BSIM_OUT_PATH=$PWD/tools/bsim BSIM_COMPONENTS_PATH=$PWD/tools/bsim/components
make -C tools/bsim everything -j "$(nproc)"
npm install --no-save zwave-js@15.34.1 @sinonjs/fake-timers@15.5.0
ZEPHYR_TOOLCHAIN_VARIANT=host west twister -p efr32zg23_bsim --fixture bsim_multi_test -T zwave/tests
```

A test (`tests/bsim/zwave`) runs in one device, which holds the stack under test on its own
radio. Except in `controller`, `inclusion`, `roles`, `routing`, `multihop` and `serial_api`, where the nodes each run a full stack on a
device of their own, its other radios, the test's peers, are the radios of further devices, driven over a
BabbleSim side channel (`tests/bsim/zwave/common`). As in Zephyr's own tests, they are BabbleSim
tests (`bstests`, which the board provides), and `-testid` says which one a device runs. Each one is
a simulation of its own, with a script in `tests_scripts` that starts its devices and the phy;
Twister runs as many at once as `-j` allows. To run one, build its image and start its script.

In `routing` the controller loses direct range to a sleeping (FLiRS) node, as the channel's
attenuation changes, and reaches it through a light, which sends the beam. It runs on the EU plan
and on the Japanese one, where the beam is fragmented.

In `multihop` six devices in a line hear only their neighbours, so that a frame passes four
repeaters, the most a route can have. Then a link in the middle breaks, another one appears, and at
last two repeaters at a time compete to pass on an Explore Frame.

There each device has random numbers of its own, the same in every run; set `SEED` to another
number to get others.

In `inclusion` a node out of the controller's range joins, leaves and joins by SmartStart over a
repeater. In `roles` two controllers share a network with two end nodes, and hand each other the SIS
and primary roles.

In `serial_api` the controller has a host outside the simulation: a script that checks single
frames, and zwave-js, which adds the light with S2, switches it and removes it. An extra device
(`host/sim_pace.c`) lets the host set the pace: a simulated millisecond passes only when the host
has nothing left to do, and zwave-js's clock and timers are replaced, so its timeouts are in
simulated time too.

GitHub runs the format check, the on-target builds and these tests on every push to `main` and on
every pull request (`.github/workflows/build.yml`). It needs the repository secret `WEST_TOKEN`: a
fine-grained token that can read the contents of the private repositories in `west.yml`.

On the boards, the `zwave_radio` and `zwave_mac` shell samples drive the radio and the MAC.

## Interop with zwave-js on the boards

The controller is either our own, `samples/zwave/serial_api`, or Silicon Labs' firmware. Ours
needs a bootloader only for firmware updates by the host: `west build -b zgm230_rb4205b
zwave/samples/zwave/serial_api`, with `--sysbuild` for MCUboot, and `west flash`, then use
`tools/zwave-js/zwjs.mjs` as below.

Silicon Labs' prebuilt NCP Serial API Controller is a black-box peer. It is in
`demo-applications.zip` of the [simplicity_sdk](https://github.com/SiliconLabs/simplicity_sdk)
release v2025.6.3:

- `protocol/z-wave/demos/zwave_ncp_serial_api_controller/zwave_ncp_serial_api_controller-brd4205b-eu.hex`
- `platform/bootloader/demos/bootloader-uart-xmodem-zwave-otw/bootloader-uart-xmodem-zwave-otw-brd4205b.s37`
  (the controller starts at 0x08006000 and needs this bootloader)

Flash both with J-Link (`JLinkExe -device EFR32ZG23BxxxF512 -if SWD -speed 4000`: `erase`,
`loadfile` the bootloader renamed to `.srec`, `loadfile` the controller). Then, with
`samples/zwave/shell` on the other board:

```
cd tools/zwave-js && npm install zwave-js
node zwjs.mjs /dev/cu.usbmodem<controller> include     # on the node: zwave_nwk start; zwave_nwk learn on
```

With the debug build of `samples/zwave/light` on the node (`zwave learn` in its shell), `include` also runs the
interview, switches the light on and off and identifies it. `listen` only logs what the
controller hears, e.g. a Lifeline report after `light toggle` or the node's removal after
`zwave reset`.

`include-s2 <seconds> <PIN>` includes the light with Security 2: zwave-js grants the S2
Unauthenticated and Authenticated keys it requests, using the PIN the light prints at boot
(`zwave dsk`, the first 5 digits of its DSK). Without the PIN only S2 Unauthenticated is
granted. zwave-js keeps its network keys in `cache/keys.json`.

`smartstart <seconds> <QR>` provisions the light from the QR code string it prints at boot
(`zwave qr`) and enables SmartStart; the light, out of a network, then joins by itself with
S2. `update <seconds> 11,<zephyr.signed.bin>` sends node 11 a new firmware image; allow 3000 s,
a 192 KB debug image of the light took 42 minutes. `multicast <seconds> 10,9` switches a group of nodes, with S2
Multicast when they are secure. `sleepy <seconds> <node>` switches the siren, or locks and unlocks
the door lock, with pauses in which it sleeps, so that each command needs a beam. The door lock is
included with `include-s2` and its PIN, which its S2 Access Control key requires.
