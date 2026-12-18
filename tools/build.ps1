param([ValidateSet('Debug','Release','Tests')][string]$Configuration='Debug')
$ErrorActionPreference='Stop'
$projectRoot=Split-Path -Parent $PSScriptRoot
$preset=switch($Configuration){'Debug'{'arm-debug'}'Release'{'arm-release'}'Tests'{'host-tests'}}
Push-Location -LiteralPath $projectRoot
try {
    $configureArgs = @('--preset', $preset)
    if ($Configuration -eq 'Tests' -and -not (Test-Path -LiteralPath 'build/host-tests/CMakeCache.txt')) {
        if (-not $env:CC) {
            $gcc = Get-Command gcc.exe -CommandType Application -ErrorAction SilentlyContinue |
                Select-Object -First 1
            $hostCompiler = if ($gcc) { $gcc.Source } else {
                $clion = Get-Command clion64.exe -CommandType Application -ErrorAction SilentlyContinue |
                    Select-Object -First 1
                if ($clion) { Join-Path (Split-Path -Parent $clion.Source) 'mingw/bin/gcc.exe' }
            }
            if (-not $hostCompiler -or -not (Test-Path -LiteralPath $hostCompiler)) {
                throw 'Native GCC not found. Set CC to the desktop compiler path.'
            }
            $configureArgs += "-DCMAKE_C_COMPILER=$hostCompiler"
        }
    }
    & cmake @configureArgs
    if($LASTEXITCODE -ne 0){throw 'CMake configure failed'}
    & cmake --build --preset $preset
    if($LASTEXITCODE -ne 0){throw 'CMake build failed'}
    if($Configuration -eq 'Tests'){
        & ctest --preset host-tests
        if($LASTEXITCODE -ne 0){throw 'Host tests failed'}
    }
} finally {Pop-Location}
