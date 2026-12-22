.. zephyr:code-sample:: zwave-light
   :name: Z-Wave light

   A Z-Wave Plus v2 Binary Switch that drives an LED.

Overview
********

The node is a Z-Wave Plus v2 Binary Switch Device Type. ``led0`` is the light, ``led1`` the
Identify indicator. Button ``sw0`` toggles the light and reports it to the Lifeline, ``sw1``
starts learn mode for inclusion or exclusion. The shell commands ``light toggle`` and
``zwave learn`` do the same from a console; ``zwave reset`` and ``zwave info`` are there too.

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
