#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0

# NWI mode ends after minutes at least
EXECUTE_TIMEOUT=300
source $(dirname "${BASH_SOURCE[0]}")/../../common/run.source

run_zwave_test tests_bsim_zwave_nwk_prj_conf 3
