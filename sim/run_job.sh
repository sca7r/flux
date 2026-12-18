# rig, part, seed: whole job, then the real hose over it, then the file for the viewer
s=""; [ "$2" = demo ] || s="_$2"
timeout 3400 python3 job.py $1 1 ${3:-3} $2 > j_$1$s.log 2>&1
timeout 1500 python3 cable.py $1 0 "$s" > c_$1$s.log 2>&1
grep -q OPERATOR j_$1$s.log && timeout 1500 python3 cable.py $1 0 ${s}_2 >> c_$1$s.log 2>&1
python3 show.py $1$s >> c_$1$s.log 2>&1
