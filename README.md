# Flux – low-cost autonomous welding robot

A 6-joint welding arm on two rigs, designed and tested in simulation before anything is machined.

- **Flux Bench** (table rig): the arm slides along the back edge of a welding table. An operator turns the part when the arm can't reach a seam.
- **Flux Gantry** (overhead rig): the arm hangs from an X-Y bridge, so it is fully autonomous with no turntable.
- **Weld AI**: you say in plain words *what* to weld; a free local model (Qwen through Ollama) decides *how*, and a checker refuses any setting outside the welding guide.

## Folders

| Folder | What is in it |
|---|---|
| `cad/` | `flux_arm.py` (the arm) and `flux_rigs.py` (both rigs, hose ring included). Run inside FreeCAD. |
| `cad/build/` | Made by `cad/tools/build_freecad.py` (not in git): `.FCStd`, `.step`, parts list, validity check, `workshop/` (laser DXF, CNC STEP, print STL). |
| `cad/tools/` | Work without FreeCAD (through `cad/shim`, a FreeCAD stand-in on cadquery): STEP export, overlap check, pictures. |
| `sim/` | MuJoCo simulation: planning, seam finding, welding, hose physics, viewer. |
| `sim/assets/`, `sim/urdf/` | Robot model and recorded runs the viewer plays. |
| `web/` | Browser demo (GitHub Pages): MuJoCo in WebAssembly replays the recorded runs; `i` button shows the system details. |
| `ros2/` | ROS 2 packages: `flux_interfaces` (seams, weld plan, `WeldJob` action), `flux_description` (both rigs with ros2_control), `flux_bringup` (controllers, launch), `flux_cell` (replay node). |
| `weldai/` | Weld AI: CAD reader, model call, checker, welding guide, 40-case test set. |
| `media/` | Latest film and pictures. |
| `scripts/` | Windows launchers (below). |
| `.github/workflows/` | Publishes `web/` to GitHub Pages on every push. |

## Use it (Windows)

Run these from `scripts\` (double-click):

1. `install.bat`: makes `.venv` in the project folder and installs MuJoCo and the rest. Nothing else on the PC changes.
2. `watch_simulation.bat`: pick a rig and a part, then watch a recorded run. Space pauses.
3. `weld_ai.bat`: type what to weld. It needs [Ollama](https://ollama.com) and asks before downloading the model (`qwen3.5:4b`, fits a 4 GB GPU).
4. `test_weld_ai.bat`: scores the model on `weldai/tests.json` and writes `weldai/score_<model>.json`.
5. `mujoco_for_all_projects.bat`: optional, puts MuJoCo into your normal Python for other projects.
6. `browser_demo.bat`: the web page on this PC (http://127.0.0.1:8000).
7. `make_git_repo.bat`: first commit under your own name, and how to push. With GitHub Pages set to "GitHub Actions",
   `.github/workflows/pages.yml` publishes the browser demo.

## Rebuild things

All commands run from the folder they live in.

```
# CAD (FreeCAD Python console): both rigs, the arm and the workshop files into cad/build
p = r"<project>\cad\tools\build_freecad.py"; exec(open(p).read(), {"__file__": p})

# CAD without FreeCAD
python cad/tools/export_step.py        python cad/tools/check_overlaps.py

# robot model for the simulation (after a CAD change)
cd sim;  python export_cad.py;  python build_urdf.py;  python check_urdf.py

# a new welding run: rig, part, seed (about 10-20 min)
cd sim;  sh run_job.sh overhead pipes 3      # or step by step:
python job.py overhead 1 3 pipes;  python cable.py overhead 0 _pipes;  python show.py overhead_pipes
python verify.py run_overhead_pipes.pkl      # contact check over the whole run
python film.py overhead_pipes film           # film (needs opencv-python imageio-ffmpeg)

# CAD checks: every part held by something, no part cutting into another (also at the slide ends)
python cad/tools/check_support.py;   python cad/tools/check_overlaps.py

# ROS 2 packages from the robot model (writes the URDF with ros2_control, meshes, controller settings; checks them)
cd sim;  python export_ros2.py
# then, on a ROS 2 (Jazzy) machine, in a workspace whose src/ links to ros2/:
colcon build && source install/setup.bash
ros2 launch flux_description view.launch.py rig:=overhead
ros2 launch flux_bringup cell.launch.py rig:=overhead replay:=overhead_pipes assets:=$PWD/../web/assets   # a recorded run through the controllers, mock hardware
python -m pytest ros2/flux_cell/test                                           # the part that runs without ROS

# browser demo files (after show.py) and its check against Python
cd sim;  python export_web.py;   cd ../web;  npm install;  npm test

# weld AI self-tests (no model needed)
cd weldai;  python test_check.py;  python test_call.py;  python test_score.py
```

## What moves in the simulation

The arm joints and both slide axes run under physics: each slide is an RS00 motor turning a 20-tooth pulley in an omega loop
on a belt fixed at both ends, with belt stretch, rail friction and a spring clamp that locks before every scan and weld
(`sim/weld.py`, class `Drive`). Pulleys, idlers, belts, cable chains and the overhead hose wheel and dancer are posed from those
axes every frame (`sim/moving.py`, the same code in `web/moving.mjs`). The hose wheels turn by how much hose the physics run
pulls through the guide (up to 0.8 m on the table rig), taken from a weighted loop on the post or mast. `web/screen.mjs` draws the
operator screen: seams, laser view, torch speed and motor load (MuJoCo inverse dynamics on the recorded motion).

## Technologies

Python, MuJoCo (physics and the browser replay), FCL (collision checks), NumPy/SciPy, FreeCAD and cadquery (CAD), three.js (page),
Qwen through Ollama (weld AI). ROS 2 comes with the real hardware (ros2_control for the motors over CAN, cameras as topics).
No vision-language-action model: welding needs millimetre repeatability that can be checked, so the language model decides
what and how, and geometry and planning decide where.

## Where it stands (simulation only)

- Overhead rig, 4 random part positions × 2 parts: every weld done, worst 1.9 mm off (demo part), 1.25 mm (pipes part).
- Table rig, one position: all 9 + all 7 welds, worst 1.0 mm, no hand-turn needed there.
- No contacts in 57,249 checked moments; the hose touched nothing (re-checked with the new hose mast, screen post and drives).
- Slide drives: under 0.3 mm following error, peak motor torque about 1.1 N·m of 5; welds moved at most 0.1 mm against the ideal slide.
- Hose stiffness, weight and spring pull are estimates until a real hose is measured.
- Weld AI: plumbing tested with stand-in models only; the real Qwen score is still to be measured.
