# Runs idf.py with the ESP-IDF v5.5.6 environment (installed via EIM).
# Usage: .\build.ps1 build | .\build.ps1 -p COM5 flash monitor
. "C:\Espressif\tools\Microsoft.v5.5.6.PowerShell_profile.ps1" | Out-Null
Set-Location $PSScriptRoot
idf.py @args
exit $LASTEXITCODE
