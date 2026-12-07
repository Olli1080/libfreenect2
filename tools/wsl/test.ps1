# Builds and tests the working tree with GCC in the WSL instance created by setup.ps1.
# Further arguments go to CMake, for example: tools\wsl\test.ps1 Debug -DENABLE_OPENGL=OFF
param(
  [ValidateSet('Release', 'Debug', 'RelWithDebInfo', 'asan', 'tsan')][string]$Config = 'Release',
  [string]$Name = 'libfreenect2-dev',
  [Parameter(ValueFromRemainingArguments = $true)][string[]]$CMakeArgs = @()
)
$repo = (Resolve-Path "$PSScriptRoot\..\..").Path

wsl.exe --distribution $Name --user root --cd $repo -- bash tools/wsl/build.sh $Config @CMakeArgs
exit $LASTEXITCODE
