"""Independent check of finished runs: true arm against true part, table and frame, every 20 ms."""
import pickle,sys,weld as w,os,collections
failed=False
for f in sys.argv[1:]:
    kind=f.split("_")[1].split(".")[0]; D=pickle.load(open("assets/"+f,"rb")); w.use(kind); last=None; bad=collections.Counter(); n=0
    extra=[w.RISER] if D["p"][2]>.86 else []
    for i in range(0,len(D["Q"]),10):
        sl=tuple(D["S"][i])
        if D["tag"][i]=="slide": continue
        if sl!=last: pl=w.Planner(kind,D["R"],D["p"],D["shapes"]+D["clamps"]+extra,sl); pl.touch=True; last=sl
        g=str(D["tag"][i]); n+=1; bad[g]+=not pl.free(D["Q"][i][-6:],"near" if g in("in","out","preflow") or g.startswith("weld") else "travel")
    print(f,n,"moments checked, contacts:",{k:v for k,v in bad.items() if v} or "none",flush=True); failed|=any(bad.values())
sys.exit(failed)
