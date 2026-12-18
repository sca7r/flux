@echo off
rem Asks how the recorded jobs turned out, then writes weldai\train.jsonl for training the model.
cd /d "%~dp0..\weldai"
..\.venv\Scripts\python record.py
..\.venv\Scripts\python record.py export
pause
