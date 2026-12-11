[CmdletBinding(PositionalBinding = $false)]
param(
    [string]$IsaacSimDir,

    [Parameter(ValueFromRemainingArguments = $true)]
    [string[]]$SimArguments
)

$ErrorActionPreference = 'Stop'
. (Join-Path $PSScriptRoot 'isaac-install.ps1')

if ($PSBoundParameters.ContainsKey('IsaacSimDir')) {
    $sim = Resolve-IsaacSimDirectory $IsaacSimDir
    if (-not $sim) {
        throw "Invalid Isaac Sim installation directory '$IsaacSimDir'. Expected python.bat and kit\python\python.exe."
    }
    Set-Content -LiteralPath $isaacSimPathFile -Value $sim -NoNewline -Encoding utf8
} else {
    $sim = Get-IsaacSimDirectory
    if (-not $sim) {
        throw 'Pass -IsaacSimDir, set ISAAC_SIM_DIR, or run start-gui.ps1 to select the Isaac Sim installation.'
    }
}
$launcher = Join-Path $sim 'python.bat'
$python = Join-Path $sim 'kit\python\python.exe'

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
