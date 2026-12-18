# rig, part, seed: whole job, then the real hose over it, then the file for the viewer. Stops at the first step that fails.
set -e
s=""; [ "$2" = demo ] || s="_$2"
trap '[ $? = 0 ] || echo "STOPPED, see j_$1$s.log and c_$1$s.log" >&2' EXIT
timeout 3400 python3 job.py $1 1 ${3:-3} $2 > j_$1$s.log 2>&1
timeout 1500 python3 cable.py $1 0 "$s" > c_$1$s.log 2>&1
if grep -q OPERATOR j_$1$s.log; then timeout 1500 python3 cable.py $1 0 ${s}_2 >> c_$1$s.log 2>&1; fi
python3 show.py $1$s >> c_$1$s.log 2>&1
