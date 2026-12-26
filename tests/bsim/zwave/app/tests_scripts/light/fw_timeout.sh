#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0

source $(dirname "${BASH_SOURCE[0]}")/../../../common/run.source

# The transfer times out after two minutes
EXECUTE_TIMEOUT=350
run_zwave_case tests_bsim_zwave_app_prj_conf 3 zwave_app::test_fw_timeout -flash_in_ram
