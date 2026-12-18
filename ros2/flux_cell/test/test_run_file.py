"""Runs without ROS: python -m pytest ros2/flux_cell/test (from the project folder)."""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, ".."))
from flux_cell import run_file
ASSETS = os.path.join(HERE, "..", "..", "..", "web", "assets")


def test_every_run_loads_and_the_chunks_cover_it():
    for run in ("mobile", "mobile_pipes", "overhead", "overhead_pipes"):
        meta, names, Q, tag = run_file.load(ASSETS, run)
        assert len(Q) == meta["frames"] and len(names) == meta["nq"]
        c = run_file.chunks(len(Q), meta["dt"])
        assert c[0][0] == 0 and c[-1][1] == len(Q) - 1 and all(a[1] == b[0] for a, b in zip(c, c[1:]))
        assert any(tag(i)[0] == "weld" and tag(i)[1] in meta["seams"] for i in range(len(Q)))
