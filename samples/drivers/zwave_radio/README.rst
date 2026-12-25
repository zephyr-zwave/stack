.. _zwave_radio_sample:

Z-Wave radio
############

The ``zwave_radio`` shell command on the radio chosen as ``zephyr,zwave-radio``: select a
frequency plan, set the transmit power, turn the receiver on (every received frame is printed,
so it also works as a sniffer) and transmit PSDUs.

.. code-block:: console

   uart:~$ zwave_radio region eu
   uart:~$ zwave_radio rx on
   uart:~$ zwave_radio tx 1 r2 c0ffee010141010a02
   rx ch1 r2 -48 dBm 7: c0 ff ee 01 41 0d 0a

For a test laboratory (5013), ``rx quiet`` and ``count`` count the received frames without printing
them, and ``stream`` transmits a carrier or a bit pattern until ``rx off``. It neither listens
first nor pauses, so use it in a shielded or cabled setup only:

.. code-block:: console

   uart:~$ zwave_radio rx off
   uart:~$ zwave_radio stream 0 r3 carrier
   uart:~$ zwave_radio rx off
   uart:~$ zwave_radio stream 1 r2 1000
   uart:~$ zwave_radio rx off
