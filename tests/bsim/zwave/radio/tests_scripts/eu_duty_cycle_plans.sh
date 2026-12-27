#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0

source $(dirname "${BASH_SOURCE[0]}")/../../common/run.source

run_zwave_case tests_bsim_zwave_radio_prj_conf 2 zwave_radio::test_eu_duty_cycle_plans
