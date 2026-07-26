import json
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
plt.rcParams.update({"axes.grid":True,"grid.alpha":0.3})
pr=json.load(open("profile.json")); hrmax={int(k):v for k,v in pr["hrmax"].items()}
rel={8:8,9:8,10:10,11:10,12:12,13:7,14:9,15:11,16:11,17:10}
xs=list(range(8,18))
fig,ax=plt.subplots(figsize=(8.8,4.1))
ax.bar([x-0.2 for x in xs],[rel[x] for x in xs],0.4,color="#E2574C",alpha=0.85,label="shipments released that hour")
ax.bar([x+0.2 for x in xs],[hrmax.get(x-8,0) for x in xs],0.4,color="#4C8BF5",alpha=0.9,label="peak drones airborne that hour")
ax.axhline(7,ls="--",color="black",lw=1.2); ax.text(17.05,7.15,"fleet = 7",fontsize=9)
for x in xs:
    if rel[x]>7: ax.annotate("",xy=(x-0.2,7.05),xytext=(x-0.2,rel[x]),arrowprops=dict(arrowstyle="->",color="#7a1f1a",lw=1))
ax.text(11.6,12.6,"released $>$ fleet $\\Rightarrow$ must stagger",color="#7a1f1a",fontsize=9)
ax.set_xticks(xs); ax.set_xticklabels([f"{h}:00" for h in xs]); ax.set_ylabel("count"); ax.set_ylim(0,14)
ax.set_title("Per hour: shipments released (red) vs peak drones simultaneously airborne (blue).\nAt the 12:00/15:00/16:00 peaks more orders arrive than 7 drones can carry at once, so the\nschedule staggers them over the 2-h window; the fleet is fully airborne (blue=7) at the busiest\ninstants, i.e. fully utilised and never exceeded. This is done by the dynamic schedule, so it\nconstrains the fleet size (via the daily workload integral), not the initial deployment.")
ax.legend(fontsize=9,loc="upper left")
fig.tight_layout(); fig.savefig("figs2/peaksinair.pdf"); fig.savefig("figs2/peaksinair.png",dpi=150); plt.close(fig)
print("peakinair regenerated")
