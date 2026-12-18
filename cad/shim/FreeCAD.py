# Local test stand-in for the few FreeCAD calls the macro uses (geometry comes from the same OpenCascade kernel).
import math
class Vector:
    def __init__(s,x=0,y=0,z=0): s.x,s.y,s.z=float(x),float(y),float(z)
    def __add__(s,o): return Vector(s.x+o.x,s.y+o.y,s.z+o.z)
    def __mul__(s,k): return Vector(s.x*k,s.y*k,s.z*k)
    def __sub__(s,o): return Vector(s.x-o.x,s.y-o.y,s.z-o.z)
    def __neg__(s): return Vector(-s.x,-s.y,-s.z)
    def __iter__(s): return iter((s.x,s.y,s.z))
    def dot(s,o): return s.x*o.x+s.y*o.y+s.z*o.z
    @property
    def Length(s): return math.sqrt(s.dot(s))
    def cross(s,o): return Vector(s.y*o.z-s.z*o.y,s.z*o.x-s.x*o.z,s.x*o.y-s.y*o.x)
GuiUp=False
DOC=None
class _O: pass
class _D:
    def __init__(s): s.Objects=[]
    def addObject(s,t,n):
        o=_O(); o.Name=n; s.Objects.append(o); return o
    def recompute(s): pass
    def saveAs(s,p): print("would save",p)
def newDocument(n):
    global DOC; DOC=_D(); return DOC
