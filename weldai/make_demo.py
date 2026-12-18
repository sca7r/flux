"""Demo part as a normal CAD file, the same sizes the simulation uses."""
import cadquery as cq
b = lambda x, y, z, c: cq.Workplane().box(x, y, z).translate(c)
a = cq.Assembly(name="demo"); a.add(b(320, 200, 5, (0, 0, 2.5)), name="base plate"); a.add(cq.Workplane().circle(40).circle(37).extrude(70).translate((-100, 0, 5)), name="tube")
a.add(b(4, 160, 70, (70, 0, 40)), name="upright plate"); a.add(b(65, 4, 60, (104.5, 0, 35)), name="gusset"); a.export("demo_part.step")
