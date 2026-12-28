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

User Documentation
******************

A Z-Wave Plus v2 product comes with this documentation (5046 clauses 7.2.10 and 8.2.4). Take it as a
template: name your own buttons and say where the label is.

Adding to and removing from a Z-Wave network
============================================

With SmartStart
  A SmartStart product joins by itself. Scan the QR code on its label with a controller that has
  SmartStart, then power the sensor near the network. It is added without touching it, normally
  within 10 minutes. A sensor that is in no network is always ready for this.

By hand
  Start the add function of the controller and press ``sw1`` briefly. If the controller asks for a PIN,
  enter the first 5 digits of the Device Specific Key (DSK).

To remove the sensor, start the remove function of the controller and press ``sw1`` briefly. Any
controller can remove it. The sensor waits 20 seconds for the controller after a press; press again
if that was too short.

The DSK and the QR code are on the product's label. On the development board, which has none, the
debug build prints them at boot and on ``zwave dsk`` and ``zwave qr``.

Resetting to factory default
============================

Hold ``sw1`` for 5 seconds. The sensor tells the controller, leaves the network and forgets its keys
and associations; it is then ready to be added again. Do this only if the network's main controller
is missing or does not work any more: otherwise, remove it with the controller.

Other products in the network
=============================

The sensor works in a Z-Wave network with certified products of other manufacturers and of other
kinds. Nodes on mains power pass on messages for the others, whoever made them, so each makes the
network more reliable. This product runs on a battery and does not pass on messages.

Using the sensor
================

``sw0`` stands in for the door contact: each press opens or closes the door. The battery level is measured every hour and reported to the Lifeline, with one low battery
warning when it is low.

A controller can make ``led1`` blink to show which node this is, with an Indicator Set for Indicator
ID 0x50 (Identify).

Association groups
==================

.. list-table::

   * - Group
     - Devices
     - Use
   * - 1, Lifeline
     - 5
     - Gets a Notification Report when the door opens or closes, a Battery Report, an Indicator Report when
       Identify starts, stops or ends by itself, and a Device Reset Locally Notification at a factory reset

There are no other groups, and no groups mapped to each other.

Waking up
=========

The radio is off unless the sensor has something to send. A controller reaches it in a Wake Up
period: after its inclusion, when the interval passes (1 hour; the controller can set 1 minute to 24
hours, or none), or when ``sw1`` is pressed briefly. A press also starts learn mode, which ends by
itself. The period ends when the controller says it has nothing more, or after 10 seconds of silence.

Notifications
=============

The Notification Type is Access Control, with the events Window/Door is open (0x16) and
Window/Door is closed (0x17).

Basic command class
===================

The sensor has no Basic Command Class.

Command classes
===============

.. list-table::

   * - Command class
     - Version
     - Required security class
   * - Association
     - 2
     - Highest granted
   * - Association Group Information
     - 3
     - Highest granted
   * - Battery
     - 3
     - Highest granted
   * - Device Reset Locally
     - 1
     - Highest granted
   * - Firmware Update Meta Data
     - 8
     - Highest granted
   * - Indicator
     - 3
     - Highest granted
   * - Manufacturer Specific
     - 2
     - Highest granted
   * - Multi Channel Association
     - 3
     - Highest granted
   * - Notification
     - 8
     - Highest granted
   * - Powerlevel
     - 1
     - Highest granted
   * - Security 2
     - 2
     - None
   * - Supervision
     - 2
     - None
   * - Transport Service
     - 2
     - None
   * - Version
     - 3
     - Highest granted
   * - Wake Up
     - 3
     - Highest granted
   * - Z-Wave Plus Info
     - 2
     - None

On the European plans the radio keeps the duty cycle and power limit of EN 300 220, see
``docs/5009.md``.

With S2, the sensor also controls Supervision: it sends each Lifeline report in a Supervision Get
and repeats it up to three times until it is confirmed.

A Supervision Report never has the status WORKING. With valid parameters, the status is FAIL when:

* a Powerlevel Test Node Set comes while a test runs;
* a firmware update is asked for while one runs, or cannot be stored;
* a Firmware Update Activation Set comes with no image waiting, or the image cannot be activated;
* a Powerlevel Test Node Set or a Firmware Update command comes by multicast;
* a Wake Up Interval Set comes by multicast.

For the test lab
================

.. list-table::

   * - Function
     - How
   * - Node Information Frame, learn mode
     - Press ``sw1`` briefly
   * - Device Reset Locally Notification
     - Hold ``sw1`` for 5 seconds while in a network
   * - Wake Up Notification
     - Press ``sw1`` briefly
   * - Unsolicited Notification Report
     - Press ``sw0``
   * - SmartStart
     - Power up outside of a network
   * - Included Node Information
     - Power up in a network
   * - Firmware update
     - ``zephyr.signed.bin`` of a higher version, Firmware Target 0

Before certifying a product
===========================

As for :zephyr:code-sample:`zwave-light`.
