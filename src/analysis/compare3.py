import json,math
from core import build_milp as B
def hm(s): s=int(s); t=8*3600+s; return f"{t//3600:02d}:{(t%3600)//60:02d}:{t%60:02d}"
CAND=[(3,2,2),(2,3,2),(3,3,1)]
def release_hour_sec(h): return (h-8)*3600
out={}
print(f"{'split':>10} {'worst slack':>11} {'min slack h':>11} | min ground A/B/C (all day) | ground@release min over (c,h)")
for sp in CAND:
    fix=dict(zip('ABC',sp))
    prob,status,obj,dt,xinit,I,z,y=B.build(fixed_init=fix,time_limit=200,objective='early',DT=30)
    if prob.status!=1:
        print(sp,"INFEAS at 30s/early"); continue
    # per-shipment arrival & slack
    slacks=[]
    for s,sh in enumerate(B.S):
        for t in B.feas[s]:
            if z[(s,t)].value() and z[(s,t)].value()>0.5:
                arr=t*B.DT+sh['tau']; slacks.append((sh['e']-arr, s))
    worst=min(slacks)[0]; 
    # min ground per centre over day
    ming={c:min((I[(c,t)].value() or 0) for t in range(B.NSLOT+1)) for c in 'ABC'}
    # ground at each release hour per centre, then min over (c,h)
    gh=[]
    for h in range(8,18):
        ts=release_hour_sec(h)//B.DT
        for c in 'ABC': gh.append(I[(c,ts)].value() or 0)
    mingh=min(gh)
    out[str(sp)]={"worst_slack_min":round(worst/60,2),"min_ground_day":{c:round(v,1) for c,v in ming.items()},"min_ground_at_release":round(mingh,1)}
    print(f"{str(sp):>10} {worst/60:>9.1f}m  {hm(min(slacks)[1] and B.S[min(slacks)[1] if False else 0]['e']-worst) if False else '-':>11} | {ming['A']:.0f}/{ming['B']:.0f}/{ming['C']:.0f} | {mingh:.0f}")
json.dump(out,open("compare3.json","w"),indent=1)
# pretty slack in minutes with the shipment id of worst
print("\nWorst-slack shipment per deployment:")
for sp in CAND:
    fix=dict(zip('ABC',sp))
    # re-solve? avoid; recompute from stored? we didn't store id. recompute quickly:
print("saved compare3.json")
