.. zephyr:code-sample:: zwave-light
   :name: Z-Wave light

   A Z-Wave Plus v2 Binary Switch that drives an LED.

Overview
********

The node is a Z-Wave Plus v2 Binary Switch Device Type. ``led0`` is the light, ``led1`` the
Identify indicator. Button ``sw0`` toggles the light and reports it to the Lifeline, ``sw1``
starts learn mode for inclusion or exclusion when pressed briefly and resets the light to its
factory default when held for 5 seconds. The shell commands ``light toggle``, ``zwave learn`` and
``zwave reset`` do the same from a console; ``zwave info`` is there too.

The HomeID, NodeID, return routes and Lifeline are kept in flash, so the light
stays in its network across resets. The light state itself is not kept.

The light joins with Security 2, asking for the S2 Unauthenticated and S2 Authenticated
keys. It prints its Device Specific Key (DSK) at boot and on ``zwave dsk``; a controller
granting S2 Authenticated asks for the PIN, the first 5 digits of the DSK.

Out of a network the light is in SmartStart Learn Mode: a controller that was given its QR
code (``zwave qr``, printed at boot) includes it without any button press. In a network it
says so once at boot. ``zwave learn`` switches to classic learn mode.

The firmware can be updated over Z-Wave with the Firmware Update Meta Data command class.
MCUboot, built along with the sample, checks the signature of the new image and swaps it in. The
light confirms it once it has started and resumed its network; otherwise MCUboot goes back to
the old one at the next reset. Give the controller ``build/light/zephyr/zephyr.signed.bin`` of
a build with a higher version in the ``VERSION`` file, for Firmware Target 0.

.. warning::

   The images are signed with MCUboot's example key, which anybody has. Set
   ``SB_CONFIG_BOOT_SIGNATURE_KEY_FILE`` to your own key in a product.

Building and Running
********************

.. zephyr-app-commands::
   :zephyr-app: samples/zwave/light
   :board: zgm230_rb4205b
   :goals: build flash
   :west-args: --sysbuild

This is the release build: no shell, logging or console. The debug build has them. It also prints
the DSK and QR code, which the release does not. Run it once to note them down; they stay the same
when the release is flashed over it:

.. zephyr-app-commands::
   :zephyr-app: samples/zwave/light
   :board: zgm230_rb4205b
   :goals: build flash
   :west-args: --sysbuild
   :gen-args: -Dlight_EXTRA_CONF_FILE=../common/debug.conf

User Documentation
******************

A Z-Wave Plus v2 product comes with this documentation (5046 clauses 7.2.10 and 8.2.4). Take it as a
template: name your own buttons and say where the label is.

Adding to and removing from a Z-Wave network
============================================

With SmartStart
  A SmartStart product joins by itself. Scan the QR code on its label with a controller that has
  SmartStart, then switch the light on near the network. It is added without touching it, normally
  within 10 minutes. A light that is in no network is always ready for this.

By hand
  Start the add function of the controller and press ``sw1`` briefly. If the controller asks for a PIN,
  enter the first 5 digits of the Device Specific Key (DSK).

To remove the light, start the remove function of the controller and press ``sw1`` briefly. Any
controller can remove it. The light waits 20 seconds for the controller after a press; press again if
that was too short.

The DSK and the QR code are on the product's label. On the development board, which has none, the
debug build prints them at boot and on ``zwave dsk`` and ``zwave qr``.

Resetting to factory default
============================

Hold ``sw1`` for 5 seconds. The light tells the controller, leaves the network and forgets its keys
and associations; it is then ready to be added again. Do this only if the network's main controller
is missing or does not work any more: otherwise, remove the light with the controller.

Other products in the network
=============================

The light works in a Z-Wave network with certified products of other manufacturers and of other kinds.
Nodes on mains power, this one included, pass on messages for the others, whoever made them, so each
makes the network more reliable.

Identifying the light
=====================

A controller can make ``led1`` blink to show which node this is, with an Indicator Set for Indicator
ID 0x50 (Identify).

Association groups
==================

.. list-table::
   :header-rows: 1

   * - Group
     - Devices
     - Use
   * - 1, Lifeline
     - 5
     - Gets a Binary Switch Report when the light changes, an Indicator Report when Identify
       starts, stops or ends by itself, and a Device Reset Locally Notification at a factory reset

There are no other groups, and no groups mapped to each other.

Basic command class
===================

Basic Set turns the light off with 0x00 and on with 0x01 to 0x63 or 0xFF; other values are ignored.
Basic Get returns 0x00 when the light is off and 0xFF when it is on. Both do the same as Binary Switch.

Command classes
===============

.. list-table::
   :header-rows: 1

   * - Command class
     - Version
     - Required security class
   * - Association
     - 2
     - Highest granted
   * - Association Group Information
     - 3
     - Highest granted
   * - Basic
     - 2
     - Highest granted
   * - Binary Switch
     - 2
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
   * - Z-Wave Plus Info
     - 2
     - None

Built for the US or Europe, the light supports Z-Wave Long Range too. It joins such a network by
SmartStart only, with S2 Authenticated, and has the same command classes there. Its
capabilities never change.

The European limits on transmitting in Long Range (EN 300 220) are not applied yet. Turn
``CONFIG_ZWAVE_NWK_LR`` off in a product for Europe until they are.

With S2, the light also controls Supervision: it sends each Lifeline report in a Supervision Get and
repeats it up to three times until it is confirmed.

A Supervision Report never has the status WORKING. With valid parameters, the status is FAIL when:

* a Powerlevel Test Node Set comes while a test runs;
* a firmware update is asked for while one runs, or cannot be stored;
* a Firmware Update Activation Set comes with no image waiting, or the image cannot be activated;
* a Powerlevel Test Node Set or a Firmware Update command comes by multicast.

For the test lab
================

.. list-table::
   :header-rows: 1

   * - Function
     - How
   * - Node Information Frame, learn mode
     - Press ``sw1`` briefly
   * - Device Reset Locally Notification
     - Hold ``sw1`` for 5 seconds while in a network
   * - Unsolicited Binary Switch Report
     - Press ``sw0``
   * - SmartStart
     - Power up outside of a network
   * - Included Node Information
     - Power up in a network
   * - Firmware update
     - ``zephyr.signed.bin`` of a higher version, Firmware Target 0

Before certifying a product
===========================

* Set your Manufacturer ID, Product Type ID and Product ID in ``src/main.c``, and the Manufacturer ID
  and Firmware ID in ``CONFIG_MCUBOOT_EXTRA_IMGTOOL_ARGS`` too. The Z-Wave Alliance assigns the
  Manufacturer ID; the sample has 0xFFFF, for none.
* Sign with your own key, as above.
* Lock the debug port, so that nobody reads the keys from a unit (recommended by 5046 clause 4.2.6.2.7).
* Print the QR code and the DSK of each unit on its label, with the PIN, the first 5 digits, underlined.
