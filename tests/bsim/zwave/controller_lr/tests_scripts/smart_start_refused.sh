#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0

source $(dirname "${BASH_SOURCE[0]}")/../../common/run.source

run_zwave_case tests_bsim_zwave_controller_lr_prj_conf 3 zwave_ctl_lr::test_smart_start_refused -flash_in_ram
