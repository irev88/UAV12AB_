import json
from core import build_milp as B
def T20(W,pol):  # total flight minutes of the 2 loads on the 20 km leg (largest abs saving)
    L=B.loads_for(W,pol); return sum(20.0/B.vfast(p)*60 for p in L)
print("Per-order 2-load flight time on A->B (20 km), minutes, by policy:")
print(f"{'W':>3} {'maxload':>9} {'even':>8} {'opt':>8} {'optint':>8}  opt loads")
for W in range(11,20):
    print(f"{W:>3} {T20(W,'maxload'):>9.2f} {T20(W,'even'):>8.2f} {T20(W,'opt'):>8.2f} {T20(W,'optint'):>8.2f}  {B.loads_for(W,'opt')}")
POL=['maxload','even','opt','optint']
res={}
print("\n=== fleet-size & 6-drone test per splitting policy (60 s grid) ===")
print(f"{'policy':>8} {'T_load':>8} {'Δ vs max':>9} {'Tmin6':>8} {'bound>6?':>9} {'MILP N*':>8} {'6 feas?':>8}")
for pol in POL:
    B.build_S(pol); B.setup_grid(60)
    nS=len(B.S); Tl=sum(s['tau'] for s in B.S)/60.0
    Tmin6=Tl+(nS-6)*15/60.0; excl=Tmin6>6*660.25
    p1,st1,obj1,d1,*_=B.build(time_limit=300,objective='drones')
    Nstar=int(round(obj1)) if st1=='Optimal' else st1
    p6,st6,o6,d6,*_=B.build(fix_total=6,time_limit=300)
    feas6=(p6.status==1)
    res[pol]=dict(T_load=round(Tl,2),Tmin6=round(Tmin6,2),bound_excludes6=bool(excl),
                  Nstar=Nstar,six_feasible=bool(feas6),nS=nS)
    print(f"{pol:>8} {Tl:>8.2f} {Tl-3960.7167:>+9.2f} {Tmin6:>8.2f} {str(excl):>9} {str(Nstar):>8} {str(feas6):>8}")
res['_Tload_maxload']=3960.7167
json.dump(res,open("split_study.json","w"),indent=1)
print("\nsaved split_study.json")
