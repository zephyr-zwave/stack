#!/usr/bin/env bash
# Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
# SPDX-License-Identifier: Apache-2.0

source $(dirname "${BASH_SOURCE[0]}")/run_host.source

LIGHT_ARGS=-smart_start run_host zwave_serial_api_lr_remove_foreign python3 frames.py lr_remove_foreign
