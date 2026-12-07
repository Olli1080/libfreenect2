#!/usr/bin/env bash
# Build the fuzz targets with Clang and run each for a while, see fuzz.ps1.
# Usage: fuzz.sh [seconds per target] [workers per target; more than 1 runs the targets side by side]
# The corpus stays in the instance and grows from run to run. Inputs that fail end up in build/fuzz-findings/.
set -euo pipefail

repo="$(cd "$(dirname "$0")/../.." && pwd)"
seconds="${1:-60}"
jobs="${2:-1}"
build="$HOME/build/libfreenect2-fuzz"
findings="$repo/build/fuzz-findings"
targets=(depth_parser_fuzz rgb_parser_fuzz cpu_depth_fuzz)
sanitize="address,undefined,float-cast-overflow"

CC=clang CXX=clang++ cmake -S "$repo" -B "$build" -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBUILD_FUZZERS=ON \
  -DCMAKE_CXX_FLAGS="-fsanitize=fuzzer-no-link,$sanitize -fno-sanitize-recover=all" \
  -DCMAKE_EXE_LINKER_FLAGS="-fsanitize=$sanitize" \
  -DCMAKE_SHARED_LINKER_FLAGS="-fsanitize=$sanitize" \
  -DBUILD_EXAMPLES=OFF -DBUILD_OPENNI2_DRIVER=OFF -DENABLE_OPENGL=OFF -DENABLE_OPENCL=OFF -DENABLE_VULKAN=OFF \
  -DENABLE_CUDA=OFF -DENABLE_AUDIO=OFF
cmake --build "$build" --parallel "$(nproc)" --target "${targets[@]}"

fuzz() { # target, further libFuzzer options
  local target="$1"
  shift
  local limits=(-max_len=4096 -timeout=30)
  # One input is a whole frame, around one per second and worker. Without -len_control=0 the inputs would stay a few
  # bytes long, and so few runs would never get to try much.
  [ "$target" = cpu_depth_fuzz ] && limits=(-max_len=512 -len_control=0 -timeout=120)
  mkdir -p "$HOME/fuzz-corpus/$target"
  "$build/bin/$target" "$HOME/fuzz-corpus/$target" -max_total_time="$seconds" "${limits[@]}" \
    -print_final_stats=1 -artifact_prefix="$findings/$target-" "$@"
}

mkdir -p "$findings"
failed=0
if [ "$jobs" -le 1 ]; then
  for target in "${targets[@]}"; do
    echo "=== $target for $seconds s"
    fuzz "$target" || failed=1
  done
else
  # All targets at the same time, each with its own worker processes. Progress goes to a log per target.
  logs="$repo/build/fuzz-logs"
  mkdir -p "$logs"
  echo "=== ${targets[*]} for $seconds s with $jobs workers each, progress in build/fuzz-logs/"
  pids=()
  for target in "${targets[@]}"; do
    fuzz "$target" -fork="$jobs" > "$logs/$target.log" 2>&1 &
    pids+=($!)
  done
  for i in "${!targets[@]}"; do
    wait "${pids[$i]}" || failed=1
    echo "--- ${targets[$i]}"
    grep -E "^#[0-9]+: " "$logs/${targets[$i]}.log" | tail -1 || true
    grep -E "ERROR|runtime error|SUMMARY" "$logs/${targets[$i]}.log" | head -5 || true
  done
fi
exit "$failed"
