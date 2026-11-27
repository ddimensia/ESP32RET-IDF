# Builds and runs the host-side protocol tests with MSVC (VS Build Tools).
# Usage: .\test\host\run.ps1
$ErrorActionPreference = "Stop"
$root = Resolve-Path "$PSScriptRoot\..\.."
$vcvars = Get-ChildItem "${env:ProgramFiles(x86)}\Microsoft Visual Studio", "$env:ProgramFiles\Microsoft Visual Studio" `
    -Recurse -Filter vcvars64.bat -ErrorAction SilentlyContinue | Select-Object -First 1
if (-not $vcvars) { throw "vcvars64.bat not found (install VS Build Tools with the C++ workload)" }
$out = Join-Path $env:TEMP "esp32ret_host_test"
New-Item -ItemType Directory -Force $out | Out-Null
$proto = "$root\components\can_proto"
Push-Location $out
try {
    cmd /c "`"$($vcvars.FullName)`" >nul 2>&1 && cl /nologo /W4 /WX /std:c11 /I`"$proto\include`" `"$PSScriptRoot\test_protocols.c`" `"$proto\gvret.c`" `"$proto\slcan.c`" /Fetest_protocols.exe"
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
    & ".\test_protocols.exe"
    exit $LASTEXITCODE
} finally { Pop-Location }
