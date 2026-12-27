# Conformance tests on boards

The cases of the Alliance's test specifications 5011 (PHY and MAC layer) and 5012 (network
layer) that concern an end node that is always listening, against the
[light](../../../../samples/zwave/light) on a real board. Each case names the clauses it covers.

Two boards with an EFR32ZG23 are needed, in range of each other or joined by a cable:

1. The tester, a radio that a computer drives:

   ```
   west build -b zgm230_rb4205b tests/boards/zwave/conformance --sysbuild
   ```

2. The light, with its debug shell, and with shell commands in place of its buttons:

   ```
   west build -b zgm230_rb4205b samples/zwave/light --sysbuild -- \
     -Dlight_EXTRA_CONF_FILE=$PWD/samples/zwave/common/debug.conf \
     -Dlight_CONFIG_INPUT_SHELL=y
   ```

Then, with Python 3 and pyserial (the first test takes the light out of its network):

```
python tests/boards/zwave/conformance/host/run.py <tester port> <light port> --region eu
```

`--only <text>` runs the cases whose name contains the text. The log named in the first line of
the output holds everything heard and sent. For another frequency plan, build the light with its
`CONFIG_ZWAVE_MAC_REGION_*`; the cases of channel configuration 3 need `jp` or `kr`. Mind which
plans may be used on the air where you are.

Frames are sent once, so a case can fail for a frame lost on the air: run it again. On the bench,
about two of three whole runs in Europe had one or two such failures.

Not covered: 5011 clauses 3.2 to 3.5, which need radio test equipment, the beam cases whose
device under test is a controller (the light's beams are checked as a repeater), and the other
controller cases.
