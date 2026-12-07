#!/usr/bin/env bash
# Configure, build and test with GCC inside the instance, see test.ps1.
# Usage: build.sh [Release|Debug|RelWithDebInfo|asan|tsan] [cmake options...]
#   asan: address, leak and undefined behaviour sanitizers
#   tsan: thread sanitizer
set -euo pipefail

repo="$(cd "$(dirname "$0")/../.." && pwd)"
variant="${1:-Release}"
[ "$#" -gt 0 ] && shift
build="$HOME/build/libfreenect2-$variant" # inside the instance, which is much faster than /mnt/c

config="$variant"
flags=""
case "$variant" in
  # float-cast-overflow is not part of "undefined": NaN or huge values converted to integers
  asan) config=Debug; flags="-fsanitize=address,undefined,float-cast-overflow -fno-sanitize-recover=all -fno-omit-frame-pointer" ;;
  tsan) config=RelWithDebInfo; flags="-fsanitize=thread" ;;
esac

options=(-DCMAKE_BUILD_TYPE="$config" -DBUILD_TESTS=ON -DENABLE_CUDA=OFF)
if [ -n "$flags" ]; then
  options+=(-DCMAKE_CXX_FLAGS="$flags" -DCMAKE_EXE_LINKER_FLAGS="$flags" -DCMAKE_SHARED_LINKER_FLAGS="$flags")
  export UBSAN_OPTIONS=print_stacktrace=1
  export TSAN_OPTIONS=second_deadlock_stack=1
fi

# The thread sanitizer cannot cope with the address randomization of newer kernels. Switch it off for these processes
# only: the kernel setting is shared by all WSL instances.
run=()
[ "$variant" = tsan ] && run=(setarch "$(uname -m)" -R)

cmake -S "$repo" -B "$build" "${options[@]}" "$@"
"${run[@]}" cmake --build "$build" --parallel "$(nproc)" # also runs freshly built tools
"${run[@]}" ctest --test-dir "$build" --output-on-failure
