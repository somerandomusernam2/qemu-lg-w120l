@echo off
setlocal
cd /d "%~dp0" || exit /b 1
title LG W120L - modified
echo English setup preset and local app catalog. Changes are temporary.
echo Allow several minutes for boot. Run w120l-control.exe for buttons and pairing.
"runtime\python.exe" -B "companion\boot_radio.py" modified
if not errorlevel 1 exit /b 0
echo Watch launch failed. Check free space and close any other W120L instance.
pause
exit /b 1
