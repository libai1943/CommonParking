@echo off
setlocal
powershell.exe -NoProfile -ExecutionPolicy RemoteSigned -File "%~dp0protocol\start.ps1" -Interactive %*
set "status=%ERRORLEVEL%"
if "%~1"=="" pause
exit /b %status%
