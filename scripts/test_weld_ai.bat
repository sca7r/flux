@echo off
rem Scores the model on weldai\tests.json, writes weldai\score_<model>.json
cd /d "%~dp0..\weldai"
if "%WELD_MODEL%"=="" set WELD_MODEL=qwen3.5:4b
..\.venv\Scripts\python score.py
pause
