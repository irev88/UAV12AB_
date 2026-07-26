import math
from core import build_milp as B
from collections import defaultdict
prob,status,obj,dt,xinit,I,z,y=B.build(fixed_init={'A':3,'B':2,'C':2},time_limit=120,objective='empty')
CENT=B.CENT; S=B.S; DT=B.DT
init={c:int(round(xinit[c].value())) for c in CENT}
# check integrality of I
maxfrac=0;bad=[]
for k,v in I.items():
    val=v.value() or 0
    fr=abs(val-round(val))
    if fr>maxfrac: maxfrac=fr
    if fr>1e-6: bad.append((k,val))
print("Max fractional part of I:",maxfrac," #fractional:",len(bad))
for k,val in bad[:10]: print("   frac I",k,val)
# chosen flights
F=[]
for s in range(len(S)):
    for t in B.feas[s]:
        v=z[(s,t)]
        if v.value() and v.value()>0.5:
            sh=S[s]
            F.append(dict(o=sh['o'],d=sh['d'],p=sh['p'],dep=t*DT,arr=t*DT+sh['tau'],ready=t*DT+sh['tau']+30,deadline=sh['e']))
print("loaded flights:",len(F))
# simulate inventory forward to verify never negative & integer
inflow=defaultdict(int); outflow=defaultdict(int)
def rslot(dep,tau): return math.ceil((dep*DT+tau+30)/DT)
for f in F:
    outflow[(f['o'],f['dep']//DT)]+=1
    inflow[(f['d'],rslot(f['dep']//DT,f['arr']-f['dep']))]+=1
# empty none
inv={c:init[c] for c in CENT}
mininv={c:9e9 for c in CENT}
for t in range(0,661):
    for c in CENT:
        # departures at slot t already require inv>=outflow
        if inv[c]<outflow.get((c,t),0)-1e-9:
            print("NEGATIVE inv at",c,t,inv[c],outflow.get((c,t),0))
        inv[c]=inv[c]-outflow.get((c,t),0)+inflow.get((c,t+1),0)
        mininv[c]=min(mininv[c],inv[c])
print("Final inventory:",{c:inv[c] for c in CENT}," min seen:",{c:mininv[c] for c in CENT})
