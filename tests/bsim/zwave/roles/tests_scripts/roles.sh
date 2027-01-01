#!/usr/bin/env bash
# Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
# SPDX-License-Identifier: Apache-2.0

set -eu

# Real time for the simulation, in s: longer than the default, for when many run at once
EXECUTE_TIMEOUT=${EXECUTE_TIMEOUT:-240}
source ${ZEPHYR_BASE}/tests/bsim/sh_common.source

simulation_id="zwave_roles_roles"
test_exe="bs_${BOARD_TS}_tests_bsim_zwave_roles_prj_conf"
verbosity_level=2
# The PHY's resynchronization offset, in us; below BRIDGE_LATENCY_US of bridge_msg.h
mro=500
# Each device backs off by itself, the same way in every run; set SEED for another
seed=${SEED:-1}

cd ${BSIM_OUT_PATH}/bin

Execute ./${test_exe} \
    -v=${verbosity_level} -s=${simulation_id} -d=0 -mro=${mro} -testid=controller_a \
    -seed=$((seed * 100 + 0)) -flash_in_ram

Execute ./${test_exe} \
    -v=${verbosity_level} -s=${simulation_id} -d=1 -mro=${mro} -testid=controller_b \
    -seed=$((seed * 100 + 1)) -flash_in_ram

Execute ./${test_exe} \
    -v=${verbosity_level} -s=${simulation_id} -d=2 -mro=${mro} -testid=node_c \
    -seed=$((seed * 100 + 2)) -flash_in_ram

Execute ./${test_exe} \
    -v=${verbosity_level} -s=${simulation_id} -d=3 -mro=${mro} -testid=node_d \
    -seed=$((seed * 100 + 3)) -flash_in_ram

Execute ./bs_SubG_phy_v1 -v=${verbosity_level} -s=${simulation_id} \
    -D=4 -sim_length=370e6 -argschannel -at=50 \
    -argsdefmodem -RSSI_offset_std=0 -RSSI_meas_noisedB_std=0 $@

wait_for_background_jobs
