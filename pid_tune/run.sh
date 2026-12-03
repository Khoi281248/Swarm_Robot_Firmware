#!/usr/bin/env bash
# Build, flash, run the step test and save the log to data/.
#   ./run.sh          100 % duty  (motors spin for 5 s: wheels OFF the ground)
#   DUTY=0 ./run.sh   dry run, motors stay off
set -euo pipefail
cd "$(dirname "$0")"

DUTY=${DUTY:-100}
GDB=${GDB:-arm-none-eabi-gdb}
PORT=${PORT:-4242}
BUILD=build/duty$DUTY
OUT=data/step_duty${DUTY}_$(date +%Y%m%d_%H%M%S)

cmake -S . -B "$BUILD" -DCMAKE_BUILD_TYPE=Debug -DDUTY_PERCENT="$DUTY" \
      -DCMAKE_TOOLCHAIN_FILE="$PWD/../stm32/cmake/gcc-arm-none-eabi.cmake" >/dev/null
cmake --build "$BUILD"
mkdir -p data

st-util -p "$PORT" >"$BUILD/st-util.log" 2>&1 &
SERVER=$!
trap 'kill $SERVER 2>/dev/null || true' EXIT
sleep 1
kill -0 $SERVER || { cat "$BUILD/st-util.log"; exit 1; }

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
    -ex "disconnect"

python3 to_csv.py "$OUT.bin"
