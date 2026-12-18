@echo off
rem Makes this folder a git repository with your own name on the first commit. _old, .venv and run outputs stay out (.gitignore).
cd /d "%~dp0.."
where git >nul 2>nul || (echo Needs Git: https://git-scm.com & pause & exit /b 1)
rem a newer Pages workflow may arrive as github-pages.yml: git wants it in .github\workflows
if exist github-pages.yml move /y github-pages.yml .github\workflows\pages.yml >nul
if not exist .git git init -b main
git add -A
git commit -m "Flux: CAD, simulation, weld AI, browser demo"
echo.
echo To put it on GitHub: make an empty repository there, then
echo   git remote add origin https://github.com/YOUR-NAME/flux.git
echo   git push -u origin main
echo and turn on Settings ^> Pages ^> Source: GitHub Actions for the browser demo.
pause
