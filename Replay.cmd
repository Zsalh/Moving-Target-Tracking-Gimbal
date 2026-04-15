@echo off
cd /d "%~dp0"
if not exist out\replay.npz (
    python run_all.py
    if errorlevel 1 goto fail
)
python -m analysis.player
if not errorlevel 1 exit /b 0
:fail
echo See README.md for the Python and compiler requirements.
pause
exit /b 1
