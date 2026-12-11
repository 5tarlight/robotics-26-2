$isaacSimPathFile = Join-Path $PSScriptRoot '.isaac-sim-dir'

function Resolve-IsaacSimDirectory([string]$Directory) {
    if ([string]::IsNullOrWhiteSpace($Directory)) {
        return
    }

    $resolved = Resolve-Path -LiteralPath $Directory -ErrorAction SilentlyContinue
    if ($resolved -and $resolved.Provider.Name -eq 'FileSystem' -and
        (Test-Path -LiteralPath (Join-Path $resolved.ProviderPath 'python.bat') -PathType Leaf) -and
        (Test-Path -LiteralPath (Join-Path $resolved.ProviderPath 'kit\python\python.exe') -PathType Leaf)) {
        return $resolved.ProviderPath
    }
}

function Get-IsaacSimDirectory {
    $sim = Resolve-IsaacSimDirectory $env:ISAAC_SIM_DIR
    if ($sim) {
        return $sim
    }
    if (Test-Path -LiteralPath $isaacSimPathFile -PathType Leaf) {
        $saved = [string](Get-Content -LiteralPath $isaacSimPathFile -Raw -Encoding utf8)
        return Resolve-IsaacSimDirectory $saved.Trim()
    }
}
