@echo off
rem Makes .venv in this folder and installs what the simulation needs. Nothing else on the PC changes.
cd /d "%~dp0.."
if not exist .venv (
  py -3 -m venv .venv || (echo Python 3 not found. Install it from python.org, tick "Add to PATH", then run this again. & pause & exit /b 1)
)
.venv\Scripts\python -m pip install --upgrade pip
.venv\Scripts\python -m pip install -r requirements.txt || (echo Install failed, see above. & pause & exit /b 1)
.venv\Scripts\python sim\view.py check
echo.
echo Done. Next: scripts\watch_simulation.bat
pause
