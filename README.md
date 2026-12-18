# Flux

Flux is a welding robot that you don't have to program. You give it the drawing of a part and say what you want welded. It finds the part on the table, measures every joint and welds it.

The aim is to weld with less time, less material and less power, without weaker welds.

**[Open the live demo](https://sca7r.github.io/flux/)** (runs in your browser, also on a phone)

![The gantry robot welding a pipe part, played 8 times faster than real](media/gantry.gif)

**Flux is a simulation today.** No real robot has been built yet. The motors, belts, hose and welding paths are tested in a physics simulator first, so mistakes cost nothing.

## What happens in a job

1. **You say what you want.** For example: "Weld the tube to the plate all round. It must hold water. Mild steel."
2. **The AI makes a plan.** It picks the joints, the order, the wire speed and the voltage. If something is missing, such as the material, it asks.
3. **A checker reads the plan.** It compares every number with a welding guide and refuses anything outside it. The AI cannot skip this step.
4. **You say yes or no.**
5. **The robot looks for the part.** A camera on the arm takes a few pictures. You can put the part down anywhere the arm can reach.
6. **It measures the joints.** Real parts never match the drawing exactly, so a laser measures where each joint really is.
7. **It welds.** The path is worked out from those measurements, so the arm stays clear of the part, the table and its own hose.

The AI decides *what* to weld and *which settings* to use. Ordinary code decides *where* the torch goes, because that has to be right to about a millimetre every time.

Steps 1 to 4 and steps 5 to 7 both work, but they are not joined yet. The simulation welds its own two test parts and does not read the AI's plan.

## Two robots, one arm

| Flux Gantry | Flux Bench |
|---|---|
| ![Gantry robot welding](media/gantry.gif) | ![Bench robot welding](media/bench.gif) |
| The arm hangs from a frame and moves in two directions above the table. It reaches all sides of the part without help. | The arm slides along the back of a welding table. If it can't reach a joint, it asks you to turn the part. |

The welding hose is often what stops a robot arm from turning freely. On the gantry it winds around a ring of rollers as the arm turns:

![The hose ring seen with the arm turned to two positions](media/Flux%20hose%20ring%20overhead.png)

## The demo

![The demo page: the robot on the left, two live displays on the right](media/demo.png)

Pick a robot and a part, then press play. Drag to look around. The two displays show what the software is doing and what the operator would see. You can move them, or shrink them with the **–** button.

<img src="media/demo-phone.png" width="240" alt="The demo on a phone">

The first load is about 20 MB or more, so give it a moment on a slow connection.

## Results so far

All of these come from the simulation.

| What was tested | Result |
|---|---|
| Gantry, 4 random part positions, 2 different parts | Every weld done. Worst distance from the joint: 1.9 mm |
| Bench, 1 part position, 2 different parts | All 16 welds done. Worst distance: 1.0 mm |
| Does the arm or hose hit anything? | No contact in 57,249 checked moments |
| Load on the slide motors | 1.1 N·m at most. They are rated for 5 |

Not known yet:

- How good the real welds look. The simulator does not melt metal.
- How stiff the real hose is. The simulation uses an estimate.
- How well the Qwen model scores on the 40 test requests. So far they have only been run with a stand-in model.

## Run it on your computer

You need Python 3. The web demo above needs nothing.

**Windows:** open the `scripts` folder and double-click:

| File | What it does |
|---|---|
| `install.bat` | Installs everything into this folder. Run it first. |
| `watch_simulation.bat` | Plays a recorded job in 3D. Space pauses it. |
| `weld_ai.bat` | Lets you type what to weld and get a plan. |
| `weld_results.bat` | Asks how finished welds turned out and writes the training file. |
| `test_weld_ai.bat` | Scores the AI on the 40 test requests. |
| `browser_demo.bat` | Runs the web demo on your computer. |

**Linux:**

```
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
.venv/bin/python sim/view.py overhead_pipes
```

Other recordings: `overhead`, `mobile` and `mobile_pipes`. "Mobile" is the bench robot, "overhead" is the gantry.

## Ask the AI for a welding plan

The AI is [Qwen](https://ollama.com/library/qwen3.5), a free model that runs on your own computer through [Ollama](https://ollama.com). The small version fits on a graphics card with 4 GB of memory. Your drawings and requests are not sent anywhere.

```
ollama pull qwen3.5:4b
cd weldai
../.venv/bin/python weld_ai.py demo_part.step "Weld the tube to the plate all round. It must hold water. Mild steel."
```

A plan looks like this (this one is a saved example, `examples/ex1.json`):

```
1. S3  tube on base plate, outside, 251 mm | leg 3 mm, 18.3 V, wire 6.2 m/min (~115 A), 10.0 mm/s, 25 s
      The tube wall is only 3 mm, so a 3 mm weld is as big as it can carry; one unbroken ring on the outside makes it watertight.
Uses: 25 s of welding, 10 g wire, 5 l gas, 18 Wh
  not welded: S4, the same ring inside the tube: not needed for a watertight joint and the torch cannot get in.
  warnings: Test with water before use: a watertight weld has to be proven, not assumed.
```

"Leg" is the width of the weld along each plate. It matters most for cost: a 4 mm weld needs about 78% more wire than a 3 mm one. So the AI is told to pick the smallest weld that is strong enough, and never to go below the guide's minimum.

The wire, gas and power are calculated, not measured. To use your own part, save it as a STEP file with one solid for each piece, placed the way it will be welded.

The settings are starting points from published welding tables. Always try them on scrap first.

## Record jobs to train the AI

Three kinds of recording are saved by themselves and compressed. Each one teaches something different.

| Recording | What is in it | What it can teach | Where |
|---|---|---|---|
| **Plans** | Your request, the AI's questions, every plan it tried, what the checker refused, your yes or no, the time, wire, gas and power, and how each weld turned out | Qwen: which welds and settings to choose | `weldai/recordings` |
| **Pictures and scans** | Every camera picture and laser scan, where the arm was, whether it worked, and how far off it was | A vision AI: where to take pictures and how to scan | `sim/recordings` |
| **Motion** | Where the arm was told to go, where it went, and the job step at that moment | How well the arm follows its path | `~/flux_recordings` |

Qwen works with words and numbers, so it learns from the plans only. Pictures and scans need a second, smaller AI, which is not built yet. Today they come from the simulator. The real camera and laser still have to be connected.

### Train Qwen

After welding, say how the welds turned out. You can also enter the size you measured:

```
cd weldai
../.venv/bin/python record.py
```

Then write the training file:

```
../.venv/bin/python record.py export
```

This makes `train.jsonl`, a list of chats that common tools for training Qwen can read.

- Only jobs you approved, where **every weld was good**, go in.
- If the same job was done well more than once, only **the one that used the least wire** goes in. That is how the AI learns to save.
- Bad jobs stay in the recordings, so you can see what went wrong.

Before you train:

- Score the model with `score.py`, train it, then score it again. If the score drops, keep the old one.
- Don't put the 40 test requests in the training file. The score would mean nothing.

The training itself is not part of this project yet. Recordings can contain your customers' words and parts, so git ignores them and they stay on your computer.

## What is in each folder

| Folder | Contents |
|---|---|
| `cad/` | The design of the arm and both robots, for FreeCAD |
| `sim/` | The simulation: finding the part, measuring, planning, welding |
| `weldai/` | The AI planner, its checker, the welding guide and the job recorder |
| `web/` | The browser demo |
| `ros2/` | Packages for running the robot with ROS 2, the common software base for robots |
| `scripts/` | Windows shortcuts |
| `media/` | Pictures and film |

## For developers

<details>
<summary>Run a new welding job in the simulation (10 to 20 minutes)</summary>

```
cd sim
source ../.venv/bin/activate
sh run_job.sh overhead pipes 3            # robot, part, random start number
python verify.py run_overhead_pipes.pkl   # did the arm touch anything?
```

It stops at the first step that fails and tells you which log to read. To make a film, install `opencv-python` and `imageio-ffmpeg`, then run `python film.py overhead_pipes film`.
</details>

<details>
<summary>Change the design</summary>

In the FreeCAD Python console, this builds both robots, the arm and the workshop files into `cad/build`:

```
p = r"<project>/cad/tools/build_freecad.py"; exec(open(p).read(), {"__file__": p})
```

Without FreeCAD:

```
python cad/tools/export_step.py      # 3D files and parts list
python cad/tools/check_support.py    # is every part held by something?
python cad/tools/check_overlaps.py   # does any part cut into another?
```

Then update the robot in the simulation:

```
cd sim
python export_cad.py
python build_urdf.py
python check_urdf.py
python export_ros2.py
```
</details>

<details>
<summary>Update the web demo</summary>

```
cd sim && python show.py overhead_pipes && python export_web.py
cd ../web && npm install && npm test
```

`npm test` checks that the browser puts the torch in the same place as the simulation. GitHub runs it before each publish and stops if it fails.
</details>

<details>
<summary>Run it with ROS 2 (Jazzy)</summary>

Run `python export_ros2.py` in `sim/` first. Then, in a workspace whose `src` folder links to `ros2/`:

```
colcon build && source install/setup.bash
ros2 launch flux_description view.launch.py rig:=overhead
ros2 launch flux_bringup cell.launch.py rig:=overhead replay:=overhead_pipes assets:=<project>/web/assets
```

The last command plays a recorded job through the robot's controllers, with pretend motors, and records the motion. Add `record:=<folder>` to save it somewhere else, or `record:=""` to switch it off.
</details>

<details>
<summary>Run the tests</summary>

```
cd weldai
python test_check.py     # the checker stops bad plans
python test_call.py      # a refused plan is tried again
python test_score.py     # the scoring works
python test_record.py    # jobs are saved, compressed and exported correctly
cd ..
python -m pytest ros2/flux_cell/test
```
</details>

Built with Python, MuJoCo (physics), three.js (web page), FreeCAD and CadQuery (design), Qwen (AI) and ROS 2.
