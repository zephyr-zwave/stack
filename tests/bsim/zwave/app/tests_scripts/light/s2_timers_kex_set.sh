#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0

source $(dirname "${BASH_SOURCE[0]}")/../../../common/run.source

# It simulates four minutes
EXECUTE_TIMEOUT=350
run_zwave_case tests_bsim_zwave_app_prj_conf 3 zwave_s2_timers::test_kex_set -flash_in_ram
