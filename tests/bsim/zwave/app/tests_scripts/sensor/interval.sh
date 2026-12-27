#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0

# Over two simulated minutes, on a busy machine.
EXECUTE_TIMEOUT=280
source $(dirname "${BASH_SOURCE[0]}")/../../../common/run.source

run_zwave_case tests_bsim_zwave_app_prj_conf_sensor 3 zwave_sensor::test_interval -flash_in_ram
