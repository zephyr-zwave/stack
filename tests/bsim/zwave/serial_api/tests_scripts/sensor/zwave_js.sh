#!/usr/bin/env bash
# Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
# SPDX-License-Identifier: Apache-2.0

source $(dirname "${BASH_SOURCE[0]}")/../run_host.source

EXE_SUFFIX=_sensor \
  run_host zwave_serial_api_sensor_zwave_js node zwave_js.mjs sensor
