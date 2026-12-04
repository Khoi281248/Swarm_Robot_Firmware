#!/usr/bin/env bash
# Build, flash, run the step test and save the log to data/.
#   ./run.sh          100 % duty  (motors spin for 5 s: wheels OFF the ground)
#   DUTY=0 ./run.sh   dry run, motors stay off
#   BASE=50 DUTY=65 ./run.sh   step while running, 50 % -> 65 % at t = 0.5 s
#   CL=2 ./run.sh     closed-loop PID test (1 = fixed gains, 2 = scheduled,
#                     3 = report gains at 1 ms)
set -euo pipefail
cd "$(dirname "$0")"

DUTY=${DUTY:-100}
BASE=${BASE:-0}
CL=${CL:-0}
GDB=${GDB:-arm-none-eabi-gdb}
PORT=${PORT:-4242}
if [ "$CL" -gt 0 ]; then NAME=closed_loop$CL
elif [ "$BASE" -gt 0 ]; then NAME=step_base${BASE}_duty$DUTY; else NAME=step_duty$DUTY; fi
BUILD=build/$NAME
OUT=data/${NAME}_$(date +%Y%m%d_%H%M%S)

cmake -S . -B "$BUILD" -DCMAKE_BUILD_TYPE=Debug -DDUTY_PERCENT="$DUTY" -DBASE_DUTY="$BASE" -DCLOSED_LOOP="$CL" \
      -DCMAKE_TOOLCHAIN_FILE="$PWD/../stm32/cmake/gcc-arm-none-eabi.cmake" >/dev/null
cmake --build "$BUILD"
mkdir -p data

st-util -p "$PORT" >"$BUILD/st-util.log" 2>&1 &
SERVER=$!
trap 'kill $SERVER 2>/dev/null || true' EXIT
sleep 1
kill -0 $SERVER || { cat "$BUILD/st-util.log"; exit 1; }

DUTY_DUMP=
[ "$CL" -gt 0 ] && DUTY_DUMP="dump binary value $OUT.duty.bin g_duty"

timeout 120 "$GDB" -batch -nx "$BUILD/pid_tune.elf" \
    -ex "target extended-remote :$PORT" \
    -ex "load" \
    -ex "monitor reset" \
    -ex "break log_ready" \
    -ex "continue" \
    -ex "print g_log_count" \
    -ex "print g_elapsed_ms" \
    -ex "print g_fault_samples" \
    -ex "dump binary value $OUT.bin g_log" \
    ${DUTY_DUMP:+-ex "$DUTY_DUMP"} \
    -ex "disconnect"

python3 to_csv.py "$OUT.bin"
