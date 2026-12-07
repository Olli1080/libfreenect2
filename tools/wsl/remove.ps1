# Deletes the WSL instance created by setup.ps1, including its disk and everything built in it.
param([string]$Name = 'libfreenect2-dev')

wsl.exe --unregister $Name
exit $LASTEXITCODE
