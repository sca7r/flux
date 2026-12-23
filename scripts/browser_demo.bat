@echo off
rem The web page as GitHub Pages serves it, on this PC: http://127.0.0.1:8000
cd /d "%~dp0.."
if exist _site rmdir /s /q _site
mkdir _site
copy web\index.html _site >nul & copy web\style.css _site >nul & copy web\*.mjs _site >nul
xcopy /e /i /q web\assets _site\assets >nul
xcopy /e /i /q sim\urdf\meshes _site\meshes >nul
start "" http://127.0.0.1:8000
.venv\Scripts\python -m http.server 8000 -d _site
