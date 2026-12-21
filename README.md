# zwave

A Z-Wave stack for Zephyr, written from the Z-Wave Alliance specifications (2026A package) and
ITU-T G.9959. It is a Zephyr module laid out like the Zephyr tree (`include/zephyr/zwave`,
`subsys/zwave`, `drivers/zwave`, `boards`, `soc`, `dts`), so it can be upstreamed later.

## Workspace

This repository is a west manifest, laid out like
[example-application](https://github.com/zephyrproject-rtos/example-application). In an existing
Zephyr workspace, apps load it as an extra module:

```
west build -b zgm230_rb4205b <app> -- -DZEPHYR_EXTRA_MODULES=<path>/zwave
```

Twister needs it in the environment instead: `ZEPHYR_EXTRA_MODULES=<path>/zwave west twister ...`.

## Hardware

- `zgm230_rb4205b`: Silicon Labs BRD4205B (ZGM230SB27HGN) radio board on a WSTK mainboard. The
  `zgm230sb27hgn` SoC (`soc/silabs`, `dts/arm/silabs/xg23`) belongs in Zephyr's own Silicon Labs
  SoC files upstream. It needs hal_silabs with the ZGM23 device headers and the xG23 module RAIL
  libraries, which upstream hal_silabs does not have yet: the local `zgm230s` branch of
  `modules/hal/silabs` adds them from Simplicity SDK 2026.6.1.

## Security

The application layer supports Security 2, version 2, as a joining node: S2 bootstrapping
(Unauthenticated, Authenticated and Access Control), singlecast encapsulation, S2 Multicast
reception, Network Layer Security and SmartStart with its QR code. The cryptography comes from
Zephyr's PSA Crypto API.

Security 0 (`COMMAND_CLASS_SECURITY`, 0x98) is not implemented, on purpose. The stack is
written from the Z-Wave Alliance specifications only, and the Security 0 chapter of the 2026A
package (5046 clause 4.2.5) does not specify its cryptography. It defines the commands, the
frame flows, the timers and the all-zero temporary key, and says commands are encapsulated
"using AES-128", but not the AES mode, how the message authentication code is computed or
which bytes it covers, nor how the encryption and authentication keys are derived from the
network key. No other document in the package defines them either. Rather than take them from
another source, S0 was left out. S2 replaces it, and Z-Wave Plus v2 does not require S0 for the
light: the node never requests the S0 key, and refuses a KEX Set granting it (KEX Fail, key).

## Tests

The native_sim tests run in a Linux container (`tools/docker`), on the host's architecture,
with the workspace mounted and build output in a Docker volume. From the workspace root:

```
zwave/tools/docker/run.sh west twister -p native_sim/native/64 -T zwave/tests -T zwave/samples -O /out/twister
```

On the boards, the `zwave_radio` and `zwave_mac` shell samples drive the radio and the MAC.

## Interop with a Silicon Labs controller

Silicon Labs' prebuilt NCP Serial API Controller is used as a black-box peer. It is in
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

With `samples/zwave/light` on the node (`light learn` in its shell), `include` also runs the
interview, switches the light on and off and identifies it. `listen` only logs what the
controller hears, e.g. a Lifeline report after `light toggle` or the node's removal after
`light reset`.

`include-s2 <seconds> <PIN>` includes the light with Security 2: zwave-js grants the S2
Unauthenticated and Authenticated keys it requests, using the PIN the light prints at boot
(`light dsk`, the first 5 digits of its DSK). Without the PIN only S2 Unauthenticated is
granted. zwave-js keeps its network keys in `cache/keys.json`.

`smartstart <seconds> <QR>` provisions the light from the QR code string it prints at boot
(`light qr`) and enables SmartStart; the light, out of a network, then joins by itself with
S2. `multicast <seconds> 10,9` switches a group of nodes, with S2 Multicast when they are
secure.
