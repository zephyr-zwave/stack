#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0

source $(dirname "${BASH_SOURCE[0]}")/../../common/run.source

# test_airtime simulates almost three minutes
EXECUTE_TIMEOUT=350
run_zwave_test tests_bsim_zwave_radio_prj_conf 2
