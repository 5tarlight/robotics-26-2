$ErrorActionPreference = 'Stop'
$sim = $env:ISAAC_SIM_DIR
if (-not $sim) {
    $sim = 'C:\isaac\isaac-sim-standalone-6.2.0-windows-x86_64'
}
$launcher = Join-Path $sim 'python.bat'
if (-not (Test-Path -LiteralPath $launcher -PathType Leaf)) {
    throw 'Set ISAAC_SIM_DIR to the Isaac Sim 6.2 installation directory.'
}

$previousPython = $env:PYTHONEXE
$previousRmw = $env:RMW_IMPLEMENTATION
try {
    $env:PYTHONEXE = '"' + (Join-Path $sim 'kit\python\python.exe') + '"'
    if (-not $env:RMW_IMPLEMENTATION) {
        $env:RMW_IMPLEMENTATION = 'rmw_fastrtps_cpp'
    }
    & $launcher (Join-Path $PSScriptRoot 'duckiebot\run.py') @args
    $exitCode = $LASTEXITCODE
} finally {
    $env:PYTHONEXE = $previousPython
    $env:RMW_IMPLEMENTATION = $previousRmw
}
exit $exitCode
