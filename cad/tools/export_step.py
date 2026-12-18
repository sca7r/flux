"""Both rigs as STEP files plus the parts list, without FreeCAD. Writes to cad/build."""
import os, sys; HERE = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [os.path.join(HERE, "..", "shim"), os.path.join(HERE, "..")]          # FreeCAD stand-in on cadquery: works without FreeCAD
import flux_rigs as r, cadquery as cq, csv
OUT = os.path.join(HERE, "..", "build"); os.makedirs(OUT, exist_ok=True)
for k in ("mobile","overhead"):
    out=r.mobile() if k=="mobile" else r.overhead(); rig,rest=out; a=cq.Assembly(name=k); bad=[]; n=0
    def put(name,s,col):
        global n
        bad.extend([name] if not s.isValid() else []); a.add(s.w,name=name.replace("/","_"),color=cq.Color(*col[:3])); n+=1
    for nm,p in rig.parts.items(): put(nm,p["shape"],p["colour"])
    for nm,s,p in r.arm_parts(rest,r.POSES[k]): put("Arm_"+nm,s,p["colour"])
    f=os.path.join(OUT, f"Flux_{k}_rig.step"); a.export(f); print(k,n,"parts, invalid:",bad or "none")

    rows=globals().setdefault("rows",[]); rows+=[[k,n_,p["how"],"%.2f"%p["mass"]] for n_,p in list(rig.parts.items())+[("Arm_"+x,y) for x,y in r.arm.parts.items()]]
csv.writer(open(os.path.join(OUT, "rig_parts_list.csv"),"w",newline="")).writerows([["Rig","Part","How it is made","Mass (kg)"]]+rows)
