#!/usr/bin/env bash
# Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
# SPDX-License-Identifier: Apache-2.0

set -eu

# Real time for the simulation, in s: longer than the default, for when many run at once
EXECUTE_TIMEOUT=${EXECUTE_TIMEOUT:-150}
source ${ZEPHYR_BASE}/tests/bsim/sh_common.source

simulation_id="zwave_app_door_lock_configuration_and_capabilities"
test_exe="bs_${BOARD_TS}_tests_bsim_zwave_app_prj_conf_door_lock"
verbosity_level=2
# The PHY's resynchronization offset, in us; below BRIDGE_LATENCY_US of bridge_msg.h
mro=500

cd ${BSIM_OUT_PATH}/bin

Execute ./${test_exe} \
    -v=${verbosity_level} -s=${simulation_id} -d=0 -mro=${mro} -testid=configuration_and_capabilities -flash_in_ram

Execute ./${test_exe} \
    -v=${verbosity_level} -s=${simulation_id} -d=1 -mro=${mro} -testid=bridge -flash_in_ram

Execute ./${test_exe} \
    -v=${verbosity_level} -s=${simulation_id} -d=2 -mro=${mro} -testid=bridge -flash_in_ram

Execute ./bs_SubG_phy_v1 -v=${verbosity_level} -s=${simulation_id} \
    -D=3 -sim_length=10e6 -argschannel -at=50 \
    -argsdefmodem -RSSI_offset_std=0 -RSSI_meas_noisedB_std=0 $@

wait_for_background_jobs
