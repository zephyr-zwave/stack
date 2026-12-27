#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0

source $(dirname "${BASH_SOURCE[0]}")/../../common/run.source

run_zwave_test tests_bsim_zwave_controller_prj_conf 2 light node -flash_in_ram
