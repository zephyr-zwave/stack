.. zephyr:code-sample:: zwave-door-lock
   :name: Z-Wave battery door lock

   A Z-Wave Plus v2 battery powered door lock that sleeps until a beam wakes it (FLiRS).

Overview
********

The node is a Z-Wave Plus v2 Door Lock Device Type. ``led0`` is the bolt, on while the door is
locked, and ``led1`` the Identify indicator. Button ``sw0`` is the bolt sensor, held while the bolt is
not out; ``lock turn`` locks and unlocks by hand; ``sw1`` or ``zwave learn`` starts learn mode. Holding
``sw1`` for 5 seconds, or ``zwave reset``, resets the node to its factory default.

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

User Documentation
******************

A Z-Wave Plus v2 product comes with this documentation (5046 clauses 7.2.10 and 8.2.4). Take it as a
template: name your own buttons and say where the label is.

Adding to and removing from a Z-Wave network
============================================

With SmartStart
  A SmartStart product joins by itself. Scan the QR code on its label with a controller that has
  SmartStart, then power the lock near the network. It is added without touching it, normally
  within 10 minutes. A lock that is in no network is always ready for this.

By hand
  Start the add function of the controller and press ``sw1`` briefly. The controller asks for a PIN:
  enter the first 5 digits of the Device Specific Key (DSK).

To remove the lock, start the remove function of the controller and press ``sw1`` briefly. Any
controller can remove it. The lock waits 20 seconds for the controller after a press; press again
if that was too short.

The DSK and the QR code are on the product's label. On the development board, which has none, the
debug build prints them at boot and on ``zwave dsk`` and ``zwave qr``.

Resetting to factory default
============================

Hold ``sw1`` for 5 seconds. The lock tells the controller, leaves the network and forgets its keys
and associations; it is then ready to be added again. Do this only if the network's main controller
is missing or does not work any more: otherwise, remove it with the controller.

Other products in the network
=============================

The lock works in a Z-Wave network with certified products of other manufacturers and of other
kinds. Nodes on mains power pass on messages for the others, whoever made them, so each makes the
network more reliable. This product runs on a battery and does not pass on messages.

Using the lock
==============

``sw0`` is the bolt sensor: while it is held the bolt is not out, and the door is reported
unsecured; releasing it secures the door. It sleeps and listens once a second for a controller, so it reacts within about two seconds.
The battery level is measured every hour and reported to the Lifeline, with one low battery
warning when it is low.

The door can only be operated by a controller that joined the lock with S2 Access Control, or with
Security 0 if it has no S2.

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
     - Gets a Door Lock Operation Report when the lock changes, a Battery Report, an Indicator Report when
       Identify starts, stops or ends by itself, and a Device Reset Locally Notification at a factory reset

There are no other groups, and no groups mapped to each other.

Basic command class
===================

Basic Set 0x00 unsecures the door and 0xFF secures it; other values are ignored. Basic Get returns
0x00 when the door is unsecured and 0xFF when it is secured. Both do the same as Door Lock.

Command classes
===============

.. list-table::

   * - Command class
     - Version
     - Required security class
   * - Association
     - 2
     - S2 Access Control or S0
   * - Association Group Information
     - 3
     - S2 Access Control or S0
   * - Basic
     - 2
     - S2 Access Control or S0
   * - Battery
     - 3
     - S2 Access Control or S0
   * - Device Reset Locally
     - 1
     - S2 Access Control or S0
   * - Door Lock
     - 4
     - S2 Access Control or S0
   * - Firmware Update Meta Data
     - 8
     - S2 Access Control or S0
   * - Indicator
     - 3
     - S2 Access Control or S0
   * - Manufacturer Specific
     - 2
     - S2 Access Control or S0
   * - Multi Channel Association
     - 3
     - S2 Access Control or S0
   * - Powerlevel
     - 1
     - S2 Access Control or S0
   * - Security 0
     - 1
     - None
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
     - S2 Access Control or S0
   * - Z-Wave Plus Info
     - 2
     - None

Built for the US or Europe, the lock supports Z-Wave Long Range too. It joins such a network by
SmartStart only, and has the same command classes there. Its capabilities never change.

On the European plans the radio keeps the duty cycle and power limit of EN 300 220, see
``docs/5009.md``.

With S2, the lock also controls Supervision: it sends each Lifeline report in a Supervision Get
and repeats it up to three times until it is confirmed.

A Supervision Report never has the status WORKING. With valid parameters, the status is FAIL when:

* a Powerlevel Test Node Set comes while a test runs;
* a firmware update is asked for while one runs, or cannot be stored;
* a Firmware Update Activation Set comes with no image waiting, or the image cannot be activated;
* a Powerlevel Test Node Set or a Firmware Update command comes by multicast;
* a Door Lock Mode other than secured or unsecured is set, or an Operation Type other than constant.

For the test lab
================

.. list-table::

   * - Function
     - How
   * - Node Information Frame, learn mode
     - Press ``sw1`` briefly
   * - Device Reset Locally Notification
     - Hold ``sw1`` for 5 seconds while in a network
   * - Unsolicited Door Lock Operation Report
     - Press or release ``sw0``
   * - SmartStart
     - Power up outside of a network
   * - Included Node Information
     - Power up in a network
   * - Firmware update
     - ``zephyr.signed.bin`` of a higher version, Firmware Target 0

Before certifying a product
===========================

As for :zephyr:code-sample:`zwave-light`.
