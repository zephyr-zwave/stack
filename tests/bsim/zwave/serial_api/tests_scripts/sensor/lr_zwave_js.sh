#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0

source $(dirname "${BASH_SOURCE[0]}")/../run_host.source

LIGHT_ARGS="-smart_start" EXE_SUFFIX=_sensor \
  run_host zwave_serial_api_sensor_lr_zwave_js node zwave_js.mjs long_range sensor
