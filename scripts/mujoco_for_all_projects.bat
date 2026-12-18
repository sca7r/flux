@echo off
rem Optional: MuJoCo in your normal Python too, for other projects.
py -3 -m pip install --user mujoco==4.2.0
py -3 -c "import mujoco; print('MuJoCo', mujoco.__version__, 'ready')"
pause
