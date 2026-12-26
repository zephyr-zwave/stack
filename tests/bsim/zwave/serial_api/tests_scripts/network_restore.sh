#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0

source $(dirname "${BASH_SOURCE[0]}")/run_host.source

run_host zwave_serial_api_network_restore python3 frames.py network_restore
