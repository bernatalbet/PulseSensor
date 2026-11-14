#!/bin/sh
# Compile main/ctrl.c on the host against stubs and run the closed-loop scenarios.
# Needs gcc (MSYS2 ucrt64 on Windows). Regenerate cal_A.txt with: python tests/gen_cal_cmds.py
set -e
cd "$(dirname "$0")"
R=../../..
GCC=${GCC:-gcc}
"$GCC" -std=gnu11 -O1 -Wall -Wno-unused-function -Wno-unused-parameter \
    -Istubs -I$R/main -I$R/components/board/include -I$R/components/pbus/include \
    -I$R/components/lps28dfw/include -I$R/components/tmag5273/include -I$R/components/motor/include \
    -include stdarg.h -o ctrl_sim.exe ctrl_sim.c -lm
./ctrl_sim.exe cal_A.txt
