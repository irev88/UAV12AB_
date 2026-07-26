import json, time
from core import build_milp as B
triples=[(a,b,7-a-b) for a in range(8) for b in range(8-a)]
res={}; t0=time.time()
for (a,b,c) in triples:
    fix={'A':a,'B':b,'C':c}
    prob,status,obj,dt,xinit,I,z,y=B.build(fixed_init=fix,time_limit=90,objective='empty')
    nempty=int(round(sum(v.value() for v in y.values() if v.value()))) if prob.status==1 else None
    res[f"({a},{b},{c})"]={"feasible":prob.status==1,"empty":nempty,"t":round(dt,1)}
    print(f"  (A={a},B={b},C={c}): empty={nempty}  ({dt:.1f}s)  elapsed={time.time()-t0:.0f}s",flush=True)
    json.dump(res,open("enum_cost.json","w"),indent=1)
best=min((k for k,v in res.items() if v["feasible"]),key=lambda k:res[k]["empty"])
print("\nMinimum repositioning split:",best,"empty=",res[best]["empty"])
import collections
ranked=sorted(((k,v["empty"]) for k,v in res.items() if v["feasible"]),key=lambda x:x[1])
print("Ranking by #empty repositioning flights (top 12):")
for k,e in ranked[:12]: print("  ",k,e)
