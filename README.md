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

## Tests

The native_sim tests run in a Linux container (`tools/docker`), on the host's architecture,
with the workspace mounted and build output in a Docker volume. From the workspace root:

```
zwave/tools/docker/run.sh west twister -p native_sim/native/64 -T zwave/tests -T zwave/samples -O /out/twister
```

On the boards, the `zwave_radio` and `zwave_mac` shell samples drive the radio and the MAC.
