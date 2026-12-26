#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0

source $(dirname "${BASH_SOURCE[0]}")/../../common/run.source

run_zwave_case tests_bsim_zwave_nwk_prj_conf 3 zwave_nwk::test_inclusion_learn_again
