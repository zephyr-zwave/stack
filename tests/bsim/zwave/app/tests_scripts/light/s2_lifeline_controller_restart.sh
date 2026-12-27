#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0

source $(dirname "${BASH_SOURCE[0]}")/../../../common/run.source

run_zwave_case tests_bsim_zwave_app_prj_conf 3 s2_lifeline_controller_restart -flash_in_ram
