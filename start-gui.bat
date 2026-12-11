@echo off
setlocal
pushd "%~dp0" || exit /b 1

"%SystemRoot%\System32\WindowsPowerShell\v1.0\powershell.exe" -NoProfile -STA -ExecutionPolicy RemoteSigned -File "%~dp0start-gui.ps1" %*
set "launcherExit=%ERRORLEVEL%"

popd
exit /b %launcherExit%
