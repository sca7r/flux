"""Overlap check: rig parts against each other at the slide ends, then the hose parts against the arm with J1 turned to its limits. Prints only problems."""
import os, sys; HERE = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [os.path.join(HERE, "..", "shim"), os.path.join(HERE, "..")]          # FreeCAD stand-in on cadquery: works without FreeCAD
import flux_rigs as r, numpy as np
for k,arg in (("mobile",()),("overhead",()),("mobile",(430.,)),("overhead",((420.,200.),)),("overhead",((-420.,-200.),))):
    rig,_=getattr(r,k)(*arg)
    P=rig.parts; print(k,len(P),"parts",round(sum(p["mass"] for p in P.values()),1),"kg")
    by={}
    for p in P.values(): by[p["group"]]=by.get(p["group"],0)+p["mass"]
    print({a:round(b,1) for a,b in by.items()})
    N=list(P); bb={n:P[n]["shape"].BoundBox for n in N}
    for i,a in enumerate(N):
        for b in N[i+1:]:
            if bb[a].intersect(bb[b]):
                v=P[a]["shape"].common(P[b]["shape"]).Volume
                if v>5: print("  overlap",a,b,round(v))

for arg in (((0.,0.),0.),((420.,200.),148.),((-420.,-200.),-148.),((0.,0.),-148.)):
    rig,place=r.overhead(*arg); P=dict(rig.parts); q=dict(r.POSES["overhead"],J1=arg[1])
    for n,s,p in r.arm_parts(place,q):
        if p["link"] in("base","shoulder","upper"): P["Arm_"+n]=dict(shape=s,link=p["link"])
    bb={n:P[n]["shape"].BoundBox for n in P}; H=[n for n in P if n.startswith("Hose")]
    for a in H:
        for b in P:
            if b in H and H.index(b)<=H.index(a) or {a,b}=={"Hose_feed","Hose_wind"} or not bb[a].intersect(bb[b]): continue
            v=P[a]["shape"].common(P[b]["shape"]).Volume
            if v>5: print(arg,"overlap",a,b,round(v),flush=True)
print("done", {n:round(rig.parts[n]["mass"],2) for n in rig.parts if n.startswith("Hose")})
