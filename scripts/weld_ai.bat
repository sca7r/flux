@echo off
cd /d "%~dp0..\weldai"
where ollama >nul 2>nul || (echo Needs Ollama: https://ollama.com & pause & exit /b 1)
if "%WELD_MODEL%"=="" set WELD_MODEL=qwen3.5:4b
ollama list | findstr /c:"%WELD_MODEL%" >nul || (
  choice /m "Download %WELD_MODEL% now (a few GB)"
  if errorlevel 2 exit /b 0
  ollama pull %WELD_MODEL%
)
set /p F=Part STEP file (Enter = demo_part.step): 
if "%F%"=="" set F=demo_part.step
set /p T=What to weld, in plain words: 
..\.venv\Scripts\python weld_ai.py "%F%" "%T%"
pause
