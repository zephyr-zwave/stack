#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0

source $(dirname "${BASH_SOURCE[0]}")/run_host.source

run_host zwave_serial_api_neighbors python3 frames.py neighbors
