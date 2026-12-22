.. zephyr:code-sample:: zwave-siren
   :name: Z-Wave battery siren

   A Z-Wave Plus v2 battery powered siren that sleeps until a beam wakes it (FLiRS).

Overview
********

The node is a Z-Wave Plus v2 Binary Switch Device Type with a siren icon. ``led0`` is the siren,
``led1`` the Identify indicator. Button ``sw0`` or ``siren toggle`` switches it by hand, ``sw1`` or
``zwave learn`` starts learn mode. Holding ``sw1`` for 5 seconds, or ``zwave reset``, resets the node
to its factory default.

The node sleeps, and listens for a wake-up beam once a second. A controller sends one before a
command, so the siren reacts within about two seconds. It stays awake for a moment after each
frame. The supply voltage is the battery level: it is measured every hour and sent to the
Lifeline, with a warning when it is low.

It joins with Security 2, asking for the S2 Unauthenticated and S2 Authenticated keys; the PIN is
the first 5 digits of the DSK printed at boot.

Firmware updates, signing and SmartStart work as in :zephyr:code-sample:`zwave-light`.

Building and Running
********************

.. zephyr-app-commands::
   :zephyr-app: samples/zwave/siren
   :board: zgm230_rb4205b
   :goals: build flash
   :west-args: --sysbuild

This is the release build: no shell, logging or console, and deep sleep (EM2) between beams. The
debug build has them, but its UART keeps the SoC out of deep sleep: only the radio sleeps. It also
prints the DSK and QR code, which the release does not. Run it once to note them down; they stay
the same when the release is flashed over it:

.. zephyr-app-commands::
   :zephyr-app: samples/zwave/siren
   :board: zgm230_rb4205b
   :goals: build flash
   :west-args: --sysbuild
   :gen-args: -Dsiren_EXTRA_CONF_FILE=../common/debug.conf

A node that is in no network does not sleep, since it waits for SmartStart inclusion.
