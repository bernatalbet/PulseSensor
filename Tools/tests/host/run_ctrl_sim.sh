#!/bin/sh
# Compile main/ctrl.c on the host against stubs and run the closed-loop scenarios.
# Needs gcc (MSYS2 ucrt64 on Windows). Regenerate cal_A.txt with: python tests/gen_cal_cmds.py
set -e
cd "$(dirname "$0")"
R=../../..
GCC=${GCC:-gcc}
# Two plants: MDIR=1 (positive duty turns the shaft angle forward) and MDIR=-1 (rev 1
# hardware), each with the calibration the host computes for it.
for MDIR in 1 -1; do
    CAL=cal_A.txt; [ "$MDIR" = "-1" ] && CAL=cal_A_rev1.txt
    echo "=== MDIR=$MDIR ($CAL)"
    "$GCC" -std=gnu11 -O1 -Wall -Wno-unused-function -Wno-unused-parameter -DMDIR=$MDIR \
        -Istubs -I$R/main -I$R/components/board/include -I$R/components/pbus/include \
        -I$R/components/lps28dfw/include -I$R/components/tmag5273/include -I$R/components/motor/include \
        -include stdarg.h -o ctrl_sim.exe ctrl_sim.c -lm
    ./ctrl_sim.exe $CAL
done
