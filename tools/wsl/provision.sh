#!/usr/bin/env bash
# Installs what building libfreenect2 and its tests needs. Runs as root inside the instance, see setup.ps1.
set -euo pipefail
export DEBIAN_FRONTEND=noninteractive

apt-get update
apt-get install -y --no-install-recommends \
  build-essential cmake pkg-config \
  clang libclang-rt-18-dev llvm \
  libusb-1.0-0-dev libturbojpeg0-dev libfmt-dev libspdlog-dev \
  libglfw3-dev libgl-dev \
  ocl-icd-opencl-dev opencl-headers opencl-clhpp-headers \
  libvulkan-dev glslc \
  libfftw3-dev libopenni2-dev libargparse-dev
