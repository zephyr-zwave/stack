#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0

source $(dirname "${BASH_SOURCE[0]}")/../../common/run.source

EXECUTE_TIMEOUT=600
SIM_ID=zwave_s2_timers
run_zwave_test tests_bsim_zwave_app_prj_conf 3 -flash_in_ram \
  "-test=zwave_s2_timers::test_short,zwave_s2_timers::test_echo"
