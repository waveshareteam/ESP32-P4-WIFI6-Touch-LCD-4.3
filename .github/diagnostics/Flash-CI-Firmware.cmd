@echo off
setlocal
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0Flash-CI-Firmware.ps1" %*
exit /b %ERRORLEVEL%
