"""Builds everything in real FreeCAD into cad/build. In the FreeCAD Python console:
    p = r"<project>\cad\tools\build_freecad.py"; exec(open(p).read(), {"__file__": p})
Writes: both rigs (.FCStd, .step), rig_parts_list.csv, check.txt, the arm (.FCStd) and workshop/ (laser DXF, CNC STEP, print STL, parts list)."""
import os, sys, importlib
CAD = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(CAD, "build")
os.makedirs(os.path.join(OUT, "workshop"), exist_ok=True)
if CAD not in sys.path:
    sys.path.insert(0, CAD)
import FreeCAD as App, flux_arm as A, flux_rigs as R
importlib.reload(A); importlib.reload(R)                                   # pick up edits without restarting FreeCAD
R.save_all(OUT)
A.build().saveAs(os.path.join(OUT, "Flux_arm.FCStd"))
A.export_all(os.path.join(OUT, "workshop"))
print("Flux build done:", OUT)
