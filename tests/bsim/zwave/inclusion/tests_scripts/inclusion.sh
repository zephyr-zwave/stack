#!/usr/bin/env bash
# Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
# SPDX-License-Identifier: Apache-2.0

set -eu

# Real time for the simulation, in s: longer than the default, for when many run at once
EXECUTE_TIMEOUT=${EXECUTE_TIMEOUT:-150}
source ${ZEPHYR_BASE}/tests/bsim/sh_common.source

simulation_id="zwave_inclusion_inclusion"
test_exe="bs_${BOARD_TS}_tests_bsim_zwave_inclusion_prj_conf"
verbosity_level=2
# The PHY's resynchronization offset, in us; below BRIDGE_LATENCY_US of bridge_msg.h
mro=500
# Each device backs off by itself, the same way in every run; set SEED for another
seed=${SEED:-1}

cd ${BSIM_OUT_PATH}/bin

# The repeater (device 1) hears the other two, which never hear each other
channel=${BSIM_OUT_PATH}/bin/${simulation_id}_channel
printf '0 200\n' > ${channel}_apart.txt
printf '%s : "%s"\n' "0 2" ${channel}_apart.txt "2 0" ${channel}_apart.txt > ${channel}.txt

Execute ./${test_exe} \
    -v=${verbosity_level} -s=${simulation_id} -d=0 -mro=${mro} -testid=controller \
    -seed=$((seed * 100 + 0)) -flash_in_ram

Execute ./${test_exe} \
    -v=${verbosity_level} -s=${simulation_id} -d=1 -mro=${mro} -testid=repeater \
    -seed=$((seed * 100 + 1)) -flash_in_ram

Execute ./${test_exe} \
    -v=${verbosity_level} -s=${simulation_id} -d=2 -mro=${mro} -testid=node \
    -seed=$((seed * 100 + 2)) -flash_in_ram

Execute ./bs_SubG_phy_v1 -v=${verbosity_level} -s=${simulation_id} \
    -D=3 -sim_length=180e6 -argschannel -at=50 \
    -file=${channel}.txt \
    -argsdefmodem -RSSI_offset_std=0 -RSSI_meas_noisedB_std=0 $@

wait_for_background_jobs
