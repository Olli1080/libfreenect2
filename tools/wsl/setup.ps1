# Creates the WSL instance for building and testing on Linux, with its disk in .wsl\ inside this repository.
# Running it again only installs what is missing.
param(
  [string]$Name = 'libfreenect2-dev',
  [string]$Image = 'Ubuntu-24.04'
)
$ErrorActionPreference = 'Stop'
$repo = (Resolve-Path "$PSScriptRoot\..\..").Path
$disk = Join-Path $repo ".wsl\$Name"
$env:WSL_UTF8 = '1'

if ((wsl.exe --list --quiet) -contains $Name) {
  Write-Host "WSL instance '$Name' exists already, provisioning it."
} else {
  Write-Host "Creating WSL instance '$Name' ($Image) in $disk"
  wsl.exe --install $Image --name $Name --location $disk --no-launch
  if ($LASTEXITCODE -ne 0) { throw "wsl --install failed with exit code $LASTEXITCODE" }
}

wsl.exe --distribution $Name --user root --cd $repo -- bash tools/wsl/provision.sh
if ($LASTEXITCODE -ne 0) { throw "provisioning failed with exit code $LASTEXITCODE" }
Write-Host "Done. Build and test with tools\wsl\test.ps1"
