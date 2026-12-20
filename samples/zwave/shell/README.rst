.. _zwave_shell_sample:

Z-Wave shell
############

The ``zwave_mac`` and ``zwave_nwk`` shell commands on the radio chosen as
``zephyr,zwave-radio``. Use one of them per board: ``zwave_mac`` drives a bare MAC, for
example to play a controller by hand; ``zwave_nwk`` runs an end node.

Two boards in one domain, the second acknowledging the first:

.. code-block:: console

   uart:~$ zwave_mac addr c0ffee01 1
   uart:~$ zwave_mac start
   uart:~$ zwave_mac send 2 1 r2 2001ff ack
   send seq 1: 0 after 11963 us

An end node in learn mode:

.. code-block:: console

   uart:~$ zwave_nwk start
   uart:~$ zwave_nwk learn on
