import cadquery as cq
from FreeCAD import Vector
c=lambda v: cq.Vector(v.x,v.y,v.z)
class BB:
    def __init__(s,b):
        for k in("xmin","xmax","ymin","ymax","zmin","zmax"): setattr(s,k[0].upper()+k[1:].capitalize(),getattr(b,k))
    def intersect(s,o): return all(getattr(s,a+"Min")<getattr(o,a+"Max") and getattr(o,a+"Min")<getattr(s,a+"Max") for a in"XYZ")
class S:
    def __init__(s,w): s.w=w
    def _l(s,o): return [q.w for q in (o if isinstance(o,(list,tuple)) else [o])]
    def fuse(s,o): return S(s.w.fuse(*s._l(o)))
    def cut(s,o): return S(s.w.cut(*s._l(o)))
    def common(s,o): return S(s.w.intersect(o.w))
    def removeSplitter(s): return S(s.w.clean())
    def makeFillet(s,r,es): return S(s.w.fillet(r,[e.w for e in es]))
    def copy(s): return S(s.w)
    def rotate(s,p,a,d): s.w=s.w.rotate(c(p),c(p)+c(a),d)
    def translate(s,v): s.w=s.w.translate(c(v))
    def isValid(s): return s.w.isValid()
    Volume=property(lambda s:s.w.Volume()); Length=property(lambda s:s.w.Length())
    BoundBox=property(lambda s:BB(s.w.BoundingBox())); Edges=property(lambda s:[S(e) for e in s.w.Edges()])
    @property
    def CenterOfGravity(s): v=cq.Shape.centerOfMass(s.w); return Vector(v.x,v.y,v.z)
    def revolve(s,p,a,d): return S(cq.Solid.revolve(s.w.outerWire(),[],d,c(p),c(p)+c(a)))
    def extrude(s,v): return S(cq.Solid.extrudeLinear(s.w.outerWire(),[],c(v)))
def makeCylinder(r,h,p,d): return S(cq.Solid.makeCylinder(r,h,c(p),c(d)))
def makeBox(x,y,z,p): return S(cq.Solid.makeBox(x,y,z,c(p)))
def makeCompound(l): return S(cq.Compound.makeCompound([q.w for q in l]))
def makeLine(a,b): return S(cq.Edge.makeLine(c(a),c(b)))
def makePolygon(p): return S(cq.Wire.assembleEdges([cq.Edge.makeLine(c(a),c(b)) for a,b in zip(p,p[1:])]))
class Arc:
    def __init__(s,a,b,d): s.a=(a,b,d)
    def toShape(s): return S(cq.Edge.makeThreePointArc(*map(c,s.a)))
def Wire(l): return S(cq.Wire.assembleEdges([q.w for q in l]))
def Face(w): return S(cq.Face.makeFromWires(w.w))
def makeLoft(ws,solid=True,ruled=False): return S(cq.Solid.makeLoft([w.w for w in ws],ruled))
def makeCone(r1,r2,h,p,d): return S(cq.Solid.makeCone(r1,r2,h,c(p),c(d)))
def makeSphere(r,p): return S(cq.Solid.makeSphere(r,c(p),cq.Vector(0,0,1),-90,90,360))
