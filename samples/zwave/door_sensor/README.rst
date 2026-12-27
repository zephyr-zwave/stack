.. zephyr:code-sample:: zwave-door-sensor
   :name: Z-Wave battery door sensor

   A Z-Wave Plus v2 battery powered door sensor that sleeps until the door moves.

Overview
********

The node is a Z-Wave Plus v2 Notification Sensor Device Type, a Reporting Sleeping End Node.
Button ``sw0`` or ``door turn`` stands in for the door contact: each press opens or closes the door,
``led0`` is on while it is open, and the Lifeline gets a Notification (Access Control, door open or
closed). Button ``sw1`` or ``zwave learn`` starts learn mode and wakes the node; ``door wake`` only
wakes it. Holding ``sw1`` for 5 seconds, or ``zwave reset``, resets the node to its factory default.
``led1`` is the Identify indicator.

The radio is off unless the node has something to send. A controller talks to it in a Wake Up
period: after its inclusion, when the interval passes (1 hour, the controller can set 1 minute to
24 hours, or none), or when ``sw1`` is pressed. The period ends when the controller says it has
nothing more, or after 10 seconds of silence. The supply voltage is the battery level: it is
measured every hour and sent to the Lifeline, with a warning when it is low.

It joins with Security 2 and asks for the S2 Unauthenticated and Authenticated keys. For the
latter the controller must be given the PIN, the first 5 digits of the DSK printed at boot, or the
QR code. Firmware updates, signing and SmartStart work as in :zephyr:code-sample:`zwave-light`.

Building and Running
********************

.. zephyr-app-commands::
   :zephyr-app: samples/zwave/door_sensor
   :board: zgm230_rb4205b
   :goals: build flash
   :west-args: --sysbuild

This is the release build: no shell, logging or console, and deep sleep (EM2). The debug build has
them, but its UART keeps the SoC out of deep sleep: only the radio sleeps. It also prints the DSK
and QR code, which the release does not. Run it once to note them down; they stay the same when
the release is flashed over it:

.. zephyr-app-commands::
   :zephyr-app: samples/zwave/door_sensor
   :board: zgm230_rb4205b
   :goals: build flash
   :west-args: --sysbuild
   :gen-args: -Ddoor_sensor_EXTRA_CONF_FILE=../common/debug.conf

The current drawn was not measured.
