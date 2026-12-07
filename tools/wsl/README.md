# Linux builds on Windows

A WSL instance of its own for building and testing with GCC. Its disk is in `.wsl/` inside this repository (ignored by
git), so it does not touch other WSL instances.

```powershell
tools\wsl\setup.ps1    # create the instance and install the build packages
tools\wsl\test.ps1     # build the working tree and run the tests (Release, or: test.ps1 Debug)
tools\wsl\test.ps1 asan  # the tests with address, leak and undefined behaviour sanitizers
tools\wsl\test.ps1 tsan  # the tests with the thread sanitizer
tools\wsl\fuzz.ps1     # fuzz parsers and CPU decoding, 60 s each (longer, in parallel: fuzz.ps1 -Seconds 3600 -Jobs 6)
tools\wsl\remove.ps1   # delete the instance again
```

The fuzz targets are in `tests/fuzz/` (CMake option `BUILD_FUZZERS`, Clang only). Their corpus stays in the instance,
inputs that make a target fail are written to `build/fuzz-findings/`.

Needs WSL 2.4.4 or later. The build uses Ubuntu's packages, not vcpkg. No test needs a Kinect; the OpenGL test needs
the display that WSLg provides.
