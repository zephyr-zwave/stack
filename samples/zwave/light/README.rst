.. zephyr:code-sample:: zwave-light
   :name: Z-Wave light

   A Z-Wave Plus v2 Binary Switch that drives an LED.

Overview
********

The node is a Z-Wave Plus v2 Binary Switch Device Type. ``led0`` is the light, ``led1`` the
Identify indicator. Button ``sw0`` toggles the light and reports it to the Lifeline, ``sw1``
starts learn mode for inclusion or exclusion. The ``light`` shell command does the same from a
console: ``light learn``, ``light toggle``, ``light reset`` and ``light info``.

The HomeID, NodeID, return routes and Lifeline are kept in flash, so the light
stays in its network across resets. The light state itself is not kept.

The light joins with Security 2, asking for the S2 Unauthenticated and S2 Authenticated
keys. It prints its Device Specific Key (DSK) at boot and on ``light dsk``; a controller
granting S2 Authenticated asks for the PIN, the first 5 digits of the DSK.

Out of a network the light is in SmartStart Learn Mode: a controller that was given its QR
code (``light qr``, printed at boot) includes it without any button press. In a network it
says so once at boot. ``light learn`` switches to classic learn mode.

Building and Running
********************

.. zephyr-app-commands::
   :zephyr-app: samples/zwave/light
   :board: zgm230_rb4205b
   :goals: build flash
