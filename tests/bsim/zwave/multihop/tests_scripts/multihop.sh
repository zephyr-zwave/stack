#!/usr/bin/env bash
# Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
# SPDX-License-Identifier: Apache-2.0

set -eu

# Real time for the simulation, in s: longer than the default, for when many run at once
EXECUTE_TIMEOUT=${EXECUTE_TIMEOUT:-600}
source ${ZEPHYR_BASE}/tests/bsim/sh_common.source

simulation_id="zwave_multihop_multihop"
test_exe="bs_${BOARD_TS}_tests_bsim_zwave_multihop_prj_conf"
verbosity_level=2
# The PHY's resynchronization offset, in us; below BRIDGE_LATENCY_US of bridge_msg.h
mro=500
# Each device backs off by itself, the same way in every run; set SEED for another
seed=${SEED:-1}

cd ${BSIM_OUT_PATH}/bin

# Six devices, each in range of some others only, by the stages of multihop.c:
#   line, 0 s:    0 - 1 - 2 - 3 - 4 - 5
#   cut, 60 s:    0 - 1 - 2 - 3   4 - 5
#   detour, 70 s: 0 - 1 - 2 - 4 - 5, and 3 at 2 only
#   ladder, 80 s: 0 - (1, 2) - (3, 4) - 5, and 1 - 2, 3 - 4
channel=${BSIM_OUT_PATH}/bin/${simulation_id}_channel
stages=(" 0-1 1-2 2-3 3-4 4-5 " " 0-1 1-2 2-3 4-5 " " 0-1 1-2 2-3 2-4 4-5 "
	" 0-1 0-2 1-2 1-3 1-4 2-3 2-4 3-4 3-5 4-5 ")
start_us=(0 60000000 70000000 80000000)
OUT_OF_RANGE=200

> ${channel}.txt
for a in 0 1 2 3 4; do
  for ((b = a + 1; b < 6; b++)); do
    file=${channel}_${a}_${b}.txt
    > ${file}
    for s in 0 1 2 3; do
      [[ "${stages[s]}" == *" $a-$b "* ]] && att=50 || att=${OUT_OF_RANGE}
      # The channel interpolates between lines: keep the last value up to the change
      [ $s -gt 0 ] && echo "$((start_us[s] - 1)) ${last}" >> ${file}
      echo "${start_us[s]} ${att}" >> ${file}
      last=${att}
    done
    printf '%s : "%s"\n' "$a $b" ${file} "$b $a" ${file} >> ${channel}.txt
  done
done

Execute ./${test_exe} \
    -v=${verbosity_level} -s=${simulation_id} -d=0 -mro=${mro} -testid=source \
    -seed=$((seed * 100 + 0))

Execute ./${test_exe} \
    -v=${verbosity_level} -s=${simulation_id} -d=1 -mro=${mro} -testid=node \
    -seed=$((seed * 100 + 1))

Execute ./${test_exe} \
    -v=${verbosity_level} -s=${simulation_id} -d=2 -mro=${mro} -testid=node \
    -seed=$((seed * 100 + 2))

Execute ./${test_exe} \
    -v=${verbosity_level} -s=${simulation_id} -d=3 -mro=${mro} -testid=node \
    -seed=$((seed * 100 + 3))

Execute ./${test_exe} \
    -v=${verbosity_level} -s=${simulation_id} -d=4 -mro=${mro} -testid=node \
    -seed=$((seed * 100 + 4))

Execute ./${test_exe} \
    -v=${verbosity_level} -s=${simulation_id} -d=5 -mro=${mro} -testid=node \
    -seed=$((seed * 100 + 5))

Execute ./bs_SubG_phy_v1 -v=${verbosity_level} -s=${simulation_id} \
    -D=6 -sim_length=110e6 -argschannel -at=50 \
    -file=${channel}.txt \
    -argsdefmodem -RSSI_offset_std=0 -RSSI_meas_noisedB_std=0 $@

wait_for_background_jobs
