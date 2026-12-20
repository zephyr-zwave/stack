.. _zwave_mac_sample:

Z-Wave MAC
##########

The ``zwave_mac`` shell command drives one Z-Wave MAC on the radio chosen as
``zephyr,zwave-radio``. Two boards in one domain, the second acknowledging the first:

.. code-block:: console

   uart:~$ zwave_mac addr c0ffee01 1
   uart:~$ zwave_mac start
   uart:~$ zwave_mac send 2 1 r2 2001ff ack
   send seq 1: 0 after 9000 us
