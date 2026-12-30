@echo off
setlocal
rem One-click build entry, delegates to build.ps1
set "ROOT=%~dp0"
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%ROOT%build.ps1" %*
exit /b %ERRORLEVEL%
