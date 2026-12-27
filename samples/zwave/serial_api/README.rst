.. _zwave_serial_api_sample:

Z-Wave Serial API controller
############################

A Z-Wave controller for a host, such as zwave-js, over a UART: the Z-Wave Host API (Z-Wave
Alliance document 5023). The board keeps the radio and the network; the host speaks to the nodes
through it, and does Security 2 and the Command Classes itself.

The UART is the one chosen as ``zephyr,zwave-serial-api``, at 115200 baud. On the ZGM230 radio
board it is the only one to the host, so the sample has no console there. The network is kept in
the storage partition. Building with ``-DEXTRA_CONF_FILE=debug.conf`` adds logging, over RTT.

Built with ``--sysbuild`` it comes with MCUboot, and the host can update the firmware (command 0x3E):
it sends ``zephyr.signed.bin`` in chunks, MCUboot installs it, and the new firmware is kept once the
host gets through to it. ``sysbuild.conf`` chooses MCUboot's public example key: a product needs its own.

The host chooses the RF region and the transmit power, which are kept, and used after a Soft Reset.
In the regions "USA (Long Range)" and "Europe (Long Range)" the board runs a Z-Wave Long Range network
next to the classic one. zwave-js: option ``rf.region``. Nodes join it by SmartStart, with the protocol
Z-Wave Long Range chosen for their QR code. In the
European regions the radio keeps the duty cycle of EN 300 220 and sends with at most 14 dBm: see
``docs/5009.md``, and prefer Long Range channel B with nodes that sleep.

In simulation (``efr32zg23_bsim``) the UART is a pseudoterminal, whose name the sample prints
when it starts. ``tests/bsim/zwave/serial_api`` shows how to run zwave-js on simulated time.
