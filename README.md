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
  SoC is the module's die, EFR32ZG23B010F512IM48 (`soc/silabs`, `dts/arm/silabs/xg23`); these
  additions belong in Zephyr's own Silicon Labs SoC files upstream.
