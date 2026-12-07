# Linux builds on Windows

A WSL instance of its own for building and testing with GCC. Its disk is in `.wsl/` inside this repository (ignored by
git), so it does not touch other WSL instances.

```powershell
tools\wsl\setup.ps1    # create the instance and install the build packages
tools\wsl\test.ps1     # build the working tree and run the tests (Release, or: test.ps1 Debug)
tools\wsl\remove.ps1   # delete the instance again
```

Needs WSL 2.4.4 or later. The build uses Ubuntu's packages, not vcpkg. No test needs a Kinect; the OpenGL test needs
the display that WSLg provides.
