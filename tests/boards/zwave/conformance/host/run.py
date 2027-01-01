# Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
# SPDX-License-Identifier: Apache-2.0
"""Run the cases of 5011 and 5012 for an end node on a light, with a second board as the tester."""

import argparse
import sys
import tempfile
import time

import mac_cases
import nwk_cases
from air import REGIONS, Air, Fail
from light import Light


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("tester", help="serial port of the tester")
    parser.add_argument("light", help="serial port of the light")
    parser.add_argument("--region", default="eu", choices=REGIONS)
    parser.add_argument("--only", default="", help="text in the names of the cases to run")
    args = parser.parse_args()
    log = tempfile.NamedTemporaryFile("w", prefix="zwave-", suffix=".log", delete=False)
    air = Air(args.tester, args.region, log)
    light = Light(args.light, air)
    failed = passed = 0
    print("log", log.name)
    light.join()
    for doc, module in (("5011", mac_cases), ("5012", nwk_cases)):
        for name, run, where in module.cases:
            name = f"{doc} {name}"
            if args.only not in name or where not in (None, "3ch" if air.ch3 else "2ch"):
                continue
            print(f"# {name}", file=log, flush=True)
            start = time.monotonic()
            air.bad.clear()
            try:
                run(light, air)
                if air.bad:
                    raise Fail("; ".join(air.bad))
                verdict, passed = "PASS", passed + 1
            except Fail as e:
                verdict, failed = f"FAIL: {e}", failed + 1
                print(verdict, file=log, flush=True)
                light.quiet(1)
                light.join()
            print(f"{time.monotonic() - start:5.1f} s  {name}: {verdict}", flush=True)
    print(f"{passed} passed, {failed} failed")
    return failed != 0


if __name__ == "__main__":
    sys.exit(main())
