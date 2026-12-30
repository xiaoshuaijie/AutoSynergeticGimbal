#!/usr/bin/env bash
# Run from the BSP root (or from the isolated CI dependency directory).
set -euo pipefail
M=$(cd "$(dirname "$0")/.." && pwd)
L=Middlewares/Third_Party/LibXR
out=build/host_tests/auto_synergetic
mkdir -p "$out"
common_flags=(
  -Wall -Wextra -Werror -std=c++20 -pthread -DLIBXR_LOG_LEVEL=0
  -DXR_LOG_MESSAGE_MAX_LEN=256 -DLIBXR_SYSTEM_linux=True
  -I$L/system/linux -I$L/lib/Eigen -I$L/src -I$L/src/{core,system,utils,structure,middleware,driver}
  -I$L/src/core/{assert,print,rw} -I$L/src/structure/queue
  -I$L/src/middleware/{database,logger,message,ramfs,terminal}
  -IModules/FHU-RoboMaster/{CMD,DR16,Motor} -I"$M"
)

case ${1:-all} in
  probe|all)
    g++ "${common_flags[@]}" -DLIBXR_DEFAULT_SCALAR=float -c "$M/tests/probe.cpp" -o "$out/probe.o"
    echo "Standalone constructor probe passed"
    if [[ ${1:-all} == probe ]]; then exit 0; fi ;;
  host|control|output) ;;
  *) echo "Usage: bash tests/run.sh [all|probe|host|control|output]" >&2; exit 2 ;;
esac
if [[ ${1:-all} != output ]]; then
  for scalar in float double; do
    g++ "${common_flags[@]}" -DLIBXR_DEFAULT_SCALAR="$scalar" "$M/tests/control_test.cpp" -o "$out/control_$scalar"
    "$out/control_$scalar"
  done
fi
if [[ ${1:-all} != control ]]; then
  g++ "${common_flags[@]}" -DLIBXR_DEFAULT_SCALAR=double -fno-access-control \
    -IModules/FHU-RoboMaster/EventBinder "$M/tests/output_test.cpp" \
    "$L"/src/middleware/{event,message/topic,message/publish}.cpp \
    "$L"/src/{structure/lockfree_list,core/libxr_mem_o3,utils/crc_o3}.cpp \
    "$L"/system/linux/{mutex,semaphore}.cpp -o "$out/output_test"
  for mask in {0..7}; do
    "$out/output_test" "$mask" "$out/events_$mask.csv"
    cut -d, -f1-11,24- "$out/events_$mask.csv" > "$out/behavior_$mask.csv"
    if ((mask)); then diff -u "$out/behavior_0.csv" "$out/behavior_$mask.csv"; fi
  done
fi
