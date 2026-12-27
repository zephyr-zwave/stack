#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0

# Each device backs off by itself
SEED=${SEED:-1}
source $(dirname "${BASH_SOURCE[0]}")/../../common/run.source

# The repeater (device 1) hears the other two, which never hear each other
exe=tests_bsim_zwave_inclusion_prj_conf
channel=${BSIM_OUT_PATH}/bin/${exe}_channel
printf '0 200\n' > ${channel}_apart.txt
printf '%s : "%s"\n' "0 2" ${channel}_apart.txt "2 0" ${channel}_apart.txt > ${channel}.txt

CHANNEL_ARGS="-file=${channel}.txt"
run_zwave_test ${exe} 3 over_repeater node -flash_in_ram
