[CmdletBinding()]
param([switch]$ChoosePath)

$ErrorActionPreference = 'Stop'
. (Join-Path $PSScriptRoot 'isaac-install.ps1')

$sim = Get-IsaacSimDirectory
if ($sim -and -not $ChoosePath) {
    & (Join-Path $PSScriptRoot 'run.ps1') --gui
    exit $LASTEXITCODE
}

Add-Type -AssemblyName System.Windows.Forms

$picker = [System.Windows.Forms.FolderBrowserDialog]::new()
$picker.Description = 'Select the Isaac Sim installation folder containing python.bat'
$picker.ShowNewFolderButton = $false
if ($sim) {
    $picker.SelectedPath = $sim
}

try {
    while ($picker.ShowDialog() -eq [System.Windows.Forms.DialogResult]::OK) {
        $dir = Resolve-IsaacSimDirectory $picker.SelectedPath
        if ($dir) {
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
