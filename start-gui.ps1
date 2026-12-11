[CmdletBinding()]
param()

$ErrorActionPreference = 'Stop'
Add-Type -AssemblyName System.Windows.Forms

$picker = [System.Windows.Forms.FolderBrowserDialog]::new()
$picker.Description = 'Select the Isaac Sim installation folder containing python.bat'
$picker.ShowNewFolderButton = $false
if ($env:ISAAC_SIM_DIR) {
    $picker.SelectedPath = $env:ISAAC_SIM_DIR
}

try {
    while ($picker.ShowDialog() -eq [System.Windows.Forms.DialogResult]::OK) {
        $dir = $picker.SelectedPath
        if ((Test-Path -LiteralPath (Join-Path $dir 'python.bat') -PathType Leaf) -and
            (Test-Path -LiteralPath (Join-Path $dir 'kit\python\python.exe') -PathType Leaf)) {
            & (Join-Path $PSScriptRoot 'run.ps1') -IsaacSimDir $dir --gui
            exit $LASTEXITCODE
        }
        [void][System.Windows.Forms.MessageBox]::Show(
            'Select the installation folder containing python.bat and kit\python\python.exe.',
            'Isaac Sim installation'
        )
    }
} finally {
    $picker.Dispose()
}
