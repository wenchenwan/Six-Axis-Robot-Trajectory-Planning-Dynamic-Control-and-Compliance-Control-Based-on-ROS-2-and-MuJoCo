#!/usr/bin/env bash
set -euo pipefail
# Usage: build_benchmark.sh /path/to/toppra /tmp/irb2400-build
TASK_HERE="$(cd "$(dirname "$0")" && pwd)"
TASK_REPO="$(cd "$TASK_HERE/../../.." && pwd)"
TASK_TOPPRA="${1:?Provide the external TOPPRA checkout}"
TASK_OUT="${2:-$(mktemp -d /tmp/irb2400-build.XXXXXX)}"
mkdir -p "$TASK_OUT"
TASK_FLAGS=(-std=c++17 -O3 -DNDEBUG -fno-math-errno -ffp-contract=fast -mtune=native -DBOOST_BIND_GLOBAL_PLACEHOLDERS)
TASK_INCLUDE=(-I"$TASK_REPO/src/lite6_studio_planner/include" -I"$TASK_REPO/src/lite6_kinematics/include" -I"$TASK_REPO/src/lite6_interfaces/include")
read -r -a TASK_DEP_FLAGS <<< "$(pkg-config --cflags pinocchio coal)"
cmake -S "$TASK_TOPPRA/cpp" -B "$TASK_OUT/toppra-build" -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_TESTING=OFF -DPYTHON_BINDINGS=OFF -DBUILD_SHARED_LIBS=OFF \
  -DBUILD_WITH_PINOCCHIO=OFF -DBUILD_WITH_qpOASES=OFF -DBUILD_WITH_GLPK=OFF
cmake --build "$TASK_OUT/toppra-build" -j2
g++ "${TASK_FLAGS[@]}" "${TASK_INCLUDE[@]}" "${TASK_DEP_FLAGS[@]}" -c "$TASK_REPO/src/lite6_studio_planner/src/curve_geometry.cpp" -o "$TASK_OUT/curve_geometry.o"
g++ "${TASK_FLAGS[@]}" "${TASK_INCLUDE[@]}" "${TASK_DEP_FLAGS[@]}" -c "$TASK_REPO/src/lite6_studio_planner/src/topp_jerk_solver.cpp" -o "$TASK_OUT/topp_original.o"
g++ "${TASK_FLAGS[@]}" "${TASK_INCLUDE[@]}" "${TASK_DEP_FLAGS[@]}" -I"$TASK_TOPPRA/cpp/src" -I"$TASK_OUT/toppra-build/src" -c "$TASK_HERE/cpp_benchmark.cpp" -o "$TASK_OUT/benchmark.o"
g++ "$TASK_OUT/benchmark.o" "$TASK_OUT/curve_geometry.o" "$TASK_OUT/topp_original.o" "$TASK_OUT/toppra-build/src/libtoppra.a" -pthread -o "$TASK_OUT/benchmark"

# One read-only observation call immediately before final output sampling.
# This source copy and executable are diagnostic, never used for formal timing.
python3 - "$TASK_REPO/src/lite6_studio_planner/src/topp_jerk_solver.cpp" "$TASK_OUT" <<'PY'
import pathlib, sys
source=pathlib.Path(sys.argv[1]).read_text()
out=pathlib.Path(sys.argv[2])
marker='  const Verify1kHzResult final_res = evaluate_1khz('
assert source.count(marker)==1
call='  ::irb2400_bench::capture_timing(timing.u, timing.v, timing.a, timing.dt);\n'
(out/'topp_observational.cpp').write_text(source.replace(marker,call+marker))
(out/'capture_declaration.hpp').write_text('#include <vector>\nnamespace irb2400_bench { void capture_timing(const std::vector<double>&, const std::vector<double>&, const std::vector<double>&, const std::vector<double>&); }\n')
PY
g++ "${TASK_FLAGS[@]}" "${TASK_INCLUDE[@]}" "${TASK_DEP_FLAGS[@]}" -include "$TASK_OUT/capture_declaration.hpp" -c "$TASK_OUT/topp_observational.cpp" -o "$TASK_OUT/topp_observational.o"
g++ "$TASK_OUT/benchmark.o" "$TASK_OUT/curve_geometry.o" "$TASK_OUT/topp_observational.o" "$TASK_OUT/toppra-build/src/libtoppra.a" -pthread -o "$TASK_OUT/benchmark_capture"
sha256sum "$TASK_REPO/src/lite6_studio_planner/src/topp_jerk_solver.cpp" "$TASK_HERE/cpp_benchmark.cpp" > "$TASK_OUT/source_hashes.txt"
printf 'BUILD_DIR=%s\n' "$TASK_OUT"
