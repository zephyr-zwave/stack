#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0

EXECUTE_TIMEOUT=240
# Each device backs off by itself
SEED=${SEED:-1}
source $(dirname "${BASH_SOURCE[0]}")/../../common/run.source

run_zwave_test tests_bsim_zwave_roles_prj_conf 4 two_controllers two_controllers -flash_in_ram
