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
