@echo off
cd /d "%~dp0.."
if not exist .venv\Scripts\python.exe (echo Run scripts\install.bat first. & pause & exit /b 1)
echo   1  Overhead rig, pipes part
echo   2  Overhead rig, demo part
echo   3  Table rig, pipes part
echo   4  Table rig, demo part
choice /c 1234 /n /m "Which run? "
set K=overhead_pipes
if errorlevel 2 set K=overhead
if errorlevel 3 set K=mobile_pipes
if errorlevel 4 set K=mobile
.venv\Scripts\python sim\view.py %K%
