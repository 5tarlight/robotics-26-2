# Windows: Isaac Sim 6.2 에 들어 있는 ROS 2 Jazzy(rclpy)로 원격조작 노드를 실행한다. ROS 2 따로 설치 불필요.
# 예) .\run_teleop.ps1 -Source fake -Mode teleop
#     .\run_teleop.ps1 -Source leader -LeaderPort COM3
#     .\run_teleop.ps1 -Source udp      (lerobot 과 rclpy 가 한 파이썬에서 안 될 때, 다른 창에서 leader_udp_sender.py 실행)
param(
    [ValidateSet('fake', 'leader', 'udp')][string]$Source = 'fake',
    [string]$LeaderPort = 'COM3',
    [string]$LeaderId = 'leader_g5',
    [string]$Mode = 'idle',
    [string]$IsaacSimDir = "$env:USERPROFILE\Downloads\isaac-sim-standalone-6.2.0-windows-x86_64",
    [string]$Python = ''   # 비우면: leader 는 .venv-lerobot 파이썬, 그 외는 Isaac Sim 파이썬
)
$ErrorActionPreference = 'Stop'
$here = $PSScriptRoot
$jazzy = Join-Path $IsaacSimDir 'exts\isaacsim.ros2.core\jazzy'
if (-not (Test-Path $jazzy)) { throw "Isaac Sim 내장 Jazzy 폴더가 없습니다: $jazzy" }

if (-not $Python) {
    $venv = Join-Path $here '..\.venv-lerobot\Scripts\python.exe'
    if ($Source -eq 'leader' -and (Test-Path $venv)) { $Python = $venv }
    else { $Python = Join-Path $IsaacSimDir 'kit\python\python.exe' }
}

$env:ROS_DISTRO = 'jazzy'
if (-not $env:RMW_IMPLEMENTATION) { $env:RMW_IMPLEMENTATION = 'rmw_fastrtps_cpp' }
$env:PATH = "$jazzy\lib;$env:PATH"
# jazzy\rclpy 안의 numpy 는 DLL(numpy.libs)이 빠져 있어 단독 파이썬에서 import 가 실패한다.
# 그래서 실행할 파이썬이 쓰는 정상 numpy 위치를 jazzy\rclpy 보다 앞에 둔다.
$venvSite = Join-Path (Split-Path (Split-Path $Python)) 'Lib\site-packages'
if (Test-Path (Join-Path $venvSite 'numpy')) {
    $numpyDir = $venvSite                                   # .venv-lerobot 등
} else {
    $numpyDir = (Get-ChildItem (Join-Path $IsaacSimDir 'extscache\omni.kit.pip_archive-*\pip_prebundle') -Directory |
                 Select-Object -First 1).FullName           # Isaac Sim 파이썬
}
$env:PYTHONPATH = "$numpyDir;$jazzy\rclpy;$here;$env:PYTHONPATH"

Write-Host "python: $Python"
Write-Host "source: $Source  (모드 키: t=teleop, i=idle)"
& $Python (Join-Path $here 'so101_teleop_node.py') --ros-args `
    -p "source:=$Source" -p "leader_port:=$LeaderPort" -p "leader_id:=$LeaderId" `
    -p "initial_mode:=$Mode" -p "calib_file:=$(Join-Path $here 'calib.yaml')"
