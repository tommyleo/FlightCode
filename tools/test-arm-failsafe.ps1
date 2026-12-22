param([string]$Compiler = 'gcc')
$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
$out = Join-Path $root 'build'
New-Item -ItemType Directory -Path $out -Force | Out-Null
$exe = Join-Path $out 'arm-failsafe-test.exe'
& $Compiler -std=c11 -Wall -Wextra -Werror "-I$root\tests\flight_control_stubs" "-I$root\src\control" "-I$root\src\drivers\receiver" "-I$root\src\drivers\imu" "-I$root\src\drivers\motors" "-I$root\src\storage" (Join-Path $root 'tests\arm_failsafe_test.c') (Join-Path $root 'src\control\flight_control.c') -lm -o $exe
if ($LASTEXITCODE -ne 0) { throw 'Arm/failsafe test compilation failed' }
& $exe
if ($LASTEXITCODE -ne 0) { throw 'Arm/failsafe regression failed' }
$unitExe = Join-Path $out 'arm-failsafe-unit-test.exe'
& $Compiler -std=c11 -Wall -Wextra -Werror (Join-Path $root 'tests\arm_failsafe_unit_test.c') -o $unitExe
if ($LASTEXITCODE -ne 0) { throw 'Arm/failsafe unit test compilation failed' }
& $unitExe
if ($LASTEXITCODE -ne 0) { throw 'Arm/failsafe unit regression failed' }
