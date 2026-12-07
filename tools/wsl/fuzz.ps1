# Fuzzes the stream parsers and the CPU depth decoding in the WSL instance created by setup.ps1.
# Failing inputs: build\fuzz-findings\
# With -Jobs above 1 the three targets run at the same time, each with that many workers.
param(
  [int]$Seconds = 60,
  [int]$Jobs = 1,
  [string]$Name = 'libfreenect2-dev'
)
$repo = (Resolve-Path "$PSScriptRoot\..\..").Path

wsl.exe --distribution $Name --user root --cd $repo -- bash tools/wsl/fuzz.sh $Seconds $Jobs
exit $LASTEXITCODE
