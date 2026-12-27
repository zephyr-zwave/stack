#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0

source $(dirname "${BASH_SOURCE[0]}")/../../common/run.source

# The controller (device 0) and the FL node (device 2) lose each other at 50 s, once the FL node
# is in the network; the repeater (device 1) stays in range of both
exe=${ROUTING_EXE:-tests_bsim_zwave_routing_prj_conf}
channel=${BSIM_OUT_PATH}/bin/${exe}_channel
printf '50000000 %d\n50000001 200\n' ${ATTENUATION} > ${channel}_cut.txt
printf '%s : "%s"\n' "0 2" ${channel}_cut.txt "2 0" ${channel}_cut.txt > ${channel}.txt

# With these the controller once sent while the FL node, out of its range, acknowledged a reply
SEED=${SEED:-11}
CHANNEL_ARGS="-file=${channel}.txt"
run_zwave_test ${exe} 3 fl_node_behind_repeater node -flash_in_ram
