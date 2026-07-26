import json, time, math
from core import build_milp as B
import pulp

triples=[(a,b,7-a-b) for a in range(8) for b in range(8-a)]
print("Testing",len(triples),"initial splits of 7 drones...")
res={}
t_start=time.time()
for (a,b,c) in triples:
    fix={'A':a,'B':b,'C':c}
    prob,status,obj,dt,xinit,I,z,y=B.build(fixed_init=fix,time_limit=150)
    feas = (prob.status==1)
    res[f"{a},{b},{c}"]={"feasible":bool(feas),"status":status,"time":round(dt,1)}
    print(f"  (A={a},B={b},C={c}): {'FEASIBLE' if feas else 'infeasible'} [{status}] {dt:.1f}s   elapsed={time.time()-t_start:.0f}s",flush=True)
    with open("enum_results.json","w") as f: json.dump(res,f,indent=1)
print("DONE in",round(time.time()-t_start,1),"s")
feas_list=[k for k,v in res.items() if v["feasible"]]
print("Feasible splits (",len(feas_list),"):",feas_list)
