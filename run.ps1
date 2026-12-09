[CmdletBinding(PositionalBinding = $false)]
param(
    [string]$IsaacSimDir = $env:ISAAC_SIM_DIR,

    [Parameter(ValueFromRemainingArguments = $true)]
    [string[]]$SimArguments
)

$ErrorActionPreference = 'Stop'
if ([string]::IsNullOrWhiteSpace($IsaacSimDir)) {
    throw 'Pass -IsaacSimDir or set ISAAC_SIM_DIR to the Isaac Sim installation directory.'
}
$sim = (Resolve-Path -LiteralPath $IsaacSimDir).ProviderPath
$launcher = Join-Path $sim 'python.bat'
$python = Join-Path $sim 'kit\python\python.exe'
if (-not (Test-Path -LiteralPath $launcher -PathType Leaf) -or
    -not (Test-Path -LiteralPath $python -PathType Leaf)) {
    throw "Invalid Isaac Sim installation directory '$sim'. Expected python.bat and kit\python\python.exe."
}

$previousPython = $env:PYTHONEXE
$previousRmw = $env:RMW_IMPLEMENTATION
try {
    $env:PYTHONEXE = '"' + $python + '"'
    if (-not $env:RMW_IMPLEMENTATION) {
        $env:RMW_IMPLEMENTATION = 'rmw_fastrtps_cpp'
    }
    & $launcher (Join-Path $PSScriptRoot 'duckiebot\run.py') @SimArguments
    $exitCode = $LASTEXITCODE
} finally {
    $env:PYTHONEXE = $previousPython
    $env:RMW_IMPLEMENTATION = $previousRmw
}
exit $exitCode
