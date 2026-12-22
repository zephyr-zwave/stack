#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0

source $(dirname "${BASH_SOURCE[0]}")/../../common/run.source

EXECUTE_TIMEOUT=600
run_zwave_test tests_bsim_zwave_app_prj_conf 3 -flash_in_ram
