.. zephyr:code-sample:: zwave-door-lock
   :name: Z-Wave battery door lock

   A Z-Wave Plus v2 battery powered door lock that sleeps until a beam wakes it (FLiRS).

Overview
********

The node is a Z-Wave Plus v2 Door Lock Device Type. ``led0`` is the bolt, on while the door is
locked, and ``led1`` the Identify indicator. Button ``sw0`` or ``lock turn`` locks and unlocks by
hand and tells the Lifeline, ``sw1`` or ``zwave learn`` starts learn mode. Holding
``sw1`` for 5 seconds, or ``zwave reset``, resets the node to its factory default.

The lock is taken as locked at boot, since the board has no bolt sensor.

The node sleeps, and listens for a wake-up beam once a second. A controller sends one before a
command, so the lock reacts within about two seconds. It stays awake for a moment after each
frame. The supply voltage is the battery level: it is measured every hour and sent to the
Lifeline, with a warning when it is low.

It joins with Security 2 and asks for the S2 Access Control key only. The controller must be given
the PIN, the first 5 digits of the DSK printed at boot, or the QR code. Without that key the door
cannot be operated over Z-Wave.

Firmware updates, signing and SmartStart work as in :zephyr:code-sample:`zwave-light`.

Building and Running
********************

.. zephyr-app-commands::
   :zephyr-app: samples/zwave/door_lock
   :board: zgm230_rb4205b
   :goals: build flash
   :west-args: --sysbuild

This is the release build: no shell, logging or console, and deep sleep (EM2) between beams. The
debug build has them, but its UART keeps the SoC out of deep sleep: only the radio sleeps. It also
prints the DSK and QR code, which the release does not. Run it once to note them down; they stay
the same when the release is flashed over it:

.. zephyr-app-commands::
   :zephyr-app: samples/zwave/door_lock
   :board: zgm230_rb4205b
   :goals: build flash
   :west-args: --sysbuild
   :gen-args: -Ddoor_lock_EXTRA_CONF_FILE=../common/debug.conf

A node that is in no network does not sleep, since it waits for SmartStart inclusion.

.. note::

   The Door Lock Device Type also mandates the Security 0 command class, for controllers without S2.
   S0 sends its network key under a well-known key during inclusion: use an S2 controller if possible.
