import sys,os,json,time
from core import build_milp as B
dt=int(sys.argv[1]); tl=int(sys.argv[2]); out=sys.argv[3]
splits=[tuple(map(int,s.strip("()").split(","))) for s in sys.argv[4:]]
res=json.load(open(out)) if os.path.exists(out) else {}
for sp in splits:
    key=str(sp)
    if key in res and res[key].get("status") in ("Optimal","Infeasible"): 
        print(dt,sp,"(cached)",res[key]); continue
    fix=dict(zip('ABC',sp))
    prob,status,obj,elapsed,*_=B.build(fixed_init=fix,time_limit=tl,objective='drones',DT=dt)
    feas=prob.status==1
    res[key]={"feasible":feas,"status":status,"t":round(elapsed,1)}
    json.dump(res,open(out,"w"))
    print(dt,sp,"FEAS" if feas else status,round(elapsed,1),"s",flush=True)
print("DONE",dt)
