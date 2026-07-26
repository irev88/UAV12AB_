import json,math
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from core import build_milp as B
od={d["split"][0]+0 and tuple(d["split"]):d for d in json.load(open("open_defl.json"))}
# recompute worst-slack WITH identity at 30s/early
CAND=[(3,2,2),(2,3,2),(3,3,1)]
worst={}
for sp in CAND:
    fix=dict(zip('ABC',sp))
    prob,st,obj,dt,xinit,I,z,y=B.build(fixed_init=fix,time_limit=200,objective='early',DT=30)
    best=None
    for s,sh in enumerate(B.S):
        for t in B.feas[s]:
            if z[(s,t)].value() and z[(s,t)].value()>0.5:
                arr=t*B.DT+sh['tau']; sl=(sh['e']-arr)/60.0
                if best is None or sl<best[0]: best=(sl,sh['o'],sh['d'],sh['p'])
    worst[sp]=best
    print(sp,"worst slack %.2f min on %s->%s %skg"%(best[0],best[1],best[2],best[3]))
json.dump({str(k):{"slack_min":round(v[0],2),"route":f"{v[1]}->{v[2]}","p":v[3]} for k,v in worst.items()},
          open("worstslack.json","w"),indent=1)

labels=["(3,2,2)","(2,3,2)","(3,3,1)"]
sps=[(3,2,2),(2,3,2),(3,3,1)]
rescue=[od[sp]["rescue_min"][0] for sp in sps]
slack=[worst[sp][0] for sp in sps]
cols=["#2ca02c" if s=="(3,2,2)" else "#9aa0a6" for s in labels]
fig,(a,b)=plt.subplots(1,2,figsize=(9.2,3.9))
bars=a.bar(labels,rescue,color=cols,edgecolor="black",lw=0.6)
a.set_ylabel("opening-only rescue delay (min)"); a.set_title("(a) Looking ONLY at 08:00\n(3,2,2) looks WORST")
for r,v in zip(bars,rescue): a.text(r.get_x()+r.get_width()/2,v+0.6,f"{v}",ha="center",fontsize=10,fontweight="bold")
a.set_ylim(0,55)
bars=b.bar(labels,slack,color=cols,edgecolor="black",lw=0.6)
b.set_ylabel("worst whole-day deadline margin (min)"); b.set_title("(b) Looking at the WHOLE day\n(3,2,2) is MOST robust")
for r,v in zip(bars,slack): b.text(r.get_x()+r.get_width()/2,v+0.05,f"{v:.2f}",ha="center",fontsize=10,fontweight="bold")
b.set_ylim(0,3.2); b.axhline(0.5,color="red",ls=":",lw=1); b.text(2.0,0.55,"fragile zone",color="red",fontsize=8,ha="right")
fig.suptitle("The inversion: the opening-only criterion and the full-horizon criterion rank the tied deployments oppositely",fontsize=10.5)
fig.tight_layout(); fig.savefig("figs2/inversion.pdf"); fig.savefig("figs2/inversion.png",dpi=150); plt.close(fig)
print("inversion figure written")
