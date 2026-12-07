#!/usr/bin/env bash
# Configure, build and test with GCC inside the instance, see test.ps1.
# Usage: build.sh [Release|Debug|RelWithDebInfo] [cmake options...]
set -euo pipefail

repo="$(cd "$(dirname "$0")/../.." && pwd)"
config="${1:-Release}"
[ "$#" -gt 0 ] && shift
build="$HOME/build/libfreenect2-$config" # inside the instance, which is much faster than /mnt/c

cmake -S "$repo" -B "$build" -DCMAKE_BUILD_TYPE="$config" -DBUILD_TESTS=ON -DENABLE_CUDA=OFF "$@"
cmake --build "$build" --parallel "$(nproc)"
ctest --test-dir "$build" --output-on-failure
