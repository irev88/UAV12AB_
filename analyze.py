import json, math
from collections import defaultdict
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt

sched=json.load(open("schedule_322_final.json"))
ZERO=[(2,1,4),(2,2,3),(2,3,2),(2,4,1),(2,5,0),(3,1,3),(3,2,2),(3,3,1),(3,4,0),
      (4,1,2),(4,2,1),(4,3,0),(5,1,1),(5,2,0),(6,1,0)]
dem08={'A':3,'B':3,'C':2}
# soonest a deferred 08:00 load at centre c can fly, via an OPENING loaded inbound (no dedicated empty)
soonest={'A':20,'C':21,'B':45}   # C->A ~19.6, A->C ~20.9, C->B ~45 min
print("=== opening-deferral analysis of the 15 zero-ferry deployments ===")
print(f"{'split':>12} {'#deferrals':>10}  deferred-at        soonest-rescue(min)")
rows=[]
for sp in ZERO:
    d={c:max(0,dem08[c]-sp[i]) for i,c in enumerate('ABC')}
    ndef=sum(d.values()); dcent=[c for c in 'ABC' if sp['ABC'.index(c)]<dem08[c]]
    resc=[soonest[c] for c in dcent]
    rows.append((sp,ndef,dcent,resc))
    print(f"{str(sp):>12} {ndef:>10}  {str(dcent):<18} {resc}")
single=[r for r in rows if r[1]==1]
print("\nSingle-opening-deferral deployments:",[r[0] for r in single])
json.dump([{ "split":list(r[0]),"ndef":r[1],"def_centres":r[2],"rescue_min":r[3]} for r in rows],
          open("open_defl.json","w"),indent=1)

# ---- peak in-air / ground profile from the (3,2,2) optimal schedule ----
events=[]
for dr in sched["drones"]:
    for f in dr["flights"]:
        events.append((f["dep"],+1)); events.append((f["arr"],-1))
events.sort()
t=0;inair=0;peak=0;peak_t=0;series=[]
for tm,d in events:
    if tm!=t: series.append((t,inair)); t=tm
    inair+=d
    if inair>peak: peak=inair; peak_t=tm
series.append((t,inair))
def hm(s): s=int(s); tot=8*3600+s; return f"{tot//3600:02d}:{(tot%3600)//60:02d}"
print(f"\nPEAK drones simultaneously airborne = {peak} at {hm(peak_t)} (of 7)")
# per-hour max in-air
hrmax=defaultdict(int)
for (tm,_) in []: pass
# recompute by scanning series segments
for i in range(len(series)-1):
    t0,ia=series[i]; 
    h=t0//3600  # hours after 08:00
    hrmax[h]=max(hrmax[h],ia)
print("Per-hour MAX drones airborne (hour: max_in_air / ground_min):")
for h in range(0,12):
    print(f"  {h+8:02d}:00  in-air<={hrmax.get(h,0)}  ground>={7-hrmax.get(h,0)}")
json.dump(dict(peak=peak,peak_t=peak_t,hrmax={str(k):v for k,v in hrmax.items()}),open("profile.json","w"))

# released shipments per hour
rel={8:8,9:8,10:10,11:10,12:12,13:7,14:9,15:11,16:11,17:10}
fig,ax=plt.subplots(figsize=(8.6,4.0))
xs=range(8,18)
ax.bar([x-0.2 for x in xs],[rel[x] for x in xs],0.4,color="#E2574C",alpha=0.85,label="shipments released that hour")
ax.bar([x+0.2 for x in xs],[hrmax.get(x-8,0) for x in xs],0.4,color="#4C8BF5",alpha=0.9,label="peak drones airborne that hour")
ax.axhline(7,ls="--",color="black",lw=1.2); ax.text(17.1,7.1,"fleet = 7",fontsize=9)
ax.set_xticks(list(xs)); ax.set_xticklabels([f"{h}:00" for h in xs])
ax.set_ylabel("count"); ax.set_title("Later peaks (12:00, 15:00, 16:00) never saturate the fleet in the air\n=> they are met by dynamic repositioning, not by more drones")
ax.legend(fontsize=9); ax.set_ylim(0,14); plt.rcParams["axes.grid"]=True; plt.rcParams["grid.alpha"]=0.3
fig.tight_layout(); import os; os.makedirs("figs2",exist_ok=True)
fig.savefig("figs2/peaksinair.pdf"); fig.savefig("figs2/peaksinair.png",dpi=150); plt.close(fig)
print("peak-in-air figure written")
