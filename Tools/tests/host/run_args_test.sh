#!/bin/sh
# Compile main/proto_args.c on the host and test it. Needs gcc (MSYS2 ucrt64 on Windows).
set -e
cd "$(dirname "$0")"
"${GCC:-gcc}" -std=gnu11 -O1 -Wall -I../../../main -o args_test.exe args_test.c ../../../main/proto_args.c
./args_test.exe
