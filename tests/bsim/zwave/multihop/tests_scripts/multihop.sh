#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0

EXECUTE_TIMEOUT=600
# Repeaters that draw the same backoff would hide collisions
SEED=${SEED:-1}
source $(dirname "${BASH_SOURCE[0]}")/../../common/run.source

# Six devices, each in range of some others only, by the stages of multihop.c:
#   line, 0 s:    0 - 1 - 2 - 3 - 4 - 5
#   cut, 60 s:    0 - 1 - 2 - 3   4 - 5
#   detour, 70 s: 0 - 1 - 2 - 4 - 5, and 3 at 2 only
#   ladder, 80 s: 0 - (1, 2) - (3, 4) - 5, and 1 - 2, 3 - 4
exe=tests_bsim_zwave_multihop_prj_conf
channel=${BSIM_OUT_PATH}/bin/${exe}_channel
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
      [[ "${stages[s]}" == *" $a-$b "* ]] && att=${ATTENUATION} || att=${OUT_OF_RANGE}
      # The channel interpolates between lines: keep the last value up to the change
      [ $s -gt 0 ] && echo "$((start_us[s] - 1)) ${last}" >> ${file}
      echo "${start_us[s]} ${att}" >> ${file}
      last=${att}
    done
    printf '%s : "%s"\n' "$a $b" ${file} "$b $a" ${file} >> ${channel}.txt
  done
done

CHANNEL_ARGS="-file=${channel}.txt"
run_zwave_test ${exe} 6 four_repeaters node "$@"
