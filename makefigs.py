import json, math
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Patch
import numpy as np

summ=json.load(open("summary.json"))
sched=json.load(open("schedule_322_final.json"))
cost=json.load(open("enum_cost.json"))

plt.rcParams.update({"font.size":11,"font.family":"DejaVu Sans","axes.grid":True,"grid.alpha":0.3})

# ---------- Fig 1: demand profile ----------
hours=sorted(summ["hourly"],key=int)
kg=[summ["hourly"][h]["kg"] for h in hours]
ship=[summ["hourly"][h]["ship"] for h in hours]
labels=[f"{h}:00" for h in hours]
fig,ax1=plt.subplots(figsize=(8.2,3.8))
bars=ax1.bar(labels,kg,color="#4C8BF5",alpha=0.85,label="Total mass (kg)")
ax1.set_ylabel("Order mass (kg)",color="#2b5fb0")
ax1.set_ylim(0,110)
for b,v in zip(bars,kg): ax1.text(b.get_x()+b.get_width()/2,v+1.5,str(v),ha="center",fontsize=8,color="#2b5fb0")
ax2=ax1.twinx(); ax2.grid(False)
ax2.plot(labels,ship,"o-",color="#E2574C",lw=2,ms=6,label="Shipments (≤10 kg loads)")
ax2.set_ylabel("Number of shipments",color="#E2574C"); ax2.set_ylim(0,15)
for x,v in zip(labels,ship): ax2.text(x,v+0.4,str(v),ha="center",fontsize=8,color="#E2574C")
ax1.set_title("Hourly delivery demand after splitting orders into ≤10 kg shipments (Appendix 2)")
ax1.set_xlabel("Order generation time")
ax1.annotate("system-wide peak\n(97 kg, 12 shipments)",xy=(4,97),xytext=(2.2,104),
             arrowprops=dict(arrowstyle="->",color="black"),fontsize=9,ha="center")
fig.tight_layout(); fig.savefig("figs/demand.pdf"); fig.savefig("figs/demand.png",dpi=150); plt.close(fig)
print("demand fig done")

# ---------- Fig 2: Gantt chart of 7 drones ----------
def t2x(sec): return 8+sec/3600.0
route_color={("A","B"):"#1f77b4",("B","A"):"#aec7e8",("B","C"):"#2ca02c",("C","B"):"#98df8a",
             ("C","A"):"#d62728",("A","C"):"#ff9896"}
fig,ax=plt.subplots(figsize=(11,5.2))
for dr in sched["drones"]:
    yv=dr["drone"]
    for fl in dr["flights"]:
        x0=t2x(fl["dep"]); x1=t2x(fl["arr"])
        ax.broken_barh([(x0,x1-x0)],(yv-0.38,0.76),facecolors=route_color[(fl["o"],fl["d"])],
                       edgecolor="black",linewidth=0.4,alpha=0.92)
ax.set_yticks(range(1,8))
ax.set_yticklabels([f"Drone {i}\n(home {sched['drones'][i-1]['start']})" for i in range(1,8)])
ax.set_xlim(8,19.1); ax.set_xticks(range(8,20))
ax.set_xticklabels([f"{h:02d}:00" for h in range(8,20)])
ax.set_xlabel("Clock time"); ax.set_ylim(0.3,7.7); ax.invert_yaxis()
ax.set_title("Optimal 7-drone schedule for initial deployment (A,B,C)=(3,2,2): 96 chained deliveries, 0 ferries")
# mark deferred B->C 8kg at 08:46
ax.annotate("only deferred 08:00 shipment\n(B→C 8 kg, departs 08:46)",xy=(t2x(2760),7),
            xytext=(9.6,7.45),arrowprops=dict(arrowstyle="->",color="black"),fontsize=8.5,ha="center")
handles=[Patch(facecolor=route_color[(o,d)],edgecolor="black",label=f"{o}→{d}") for (o,d) in route_color]
ax.legend(handles=handles,ncol=6,fontsize=8.5,loc="upper center",bbox_to_anchor=(0.5,-0.12))
fig.tight_layout(); fig.savefig("figs/gantt.pdf"); fig.savefig("figs/gantt.png",dpi=150); plt.close(fig)
print("gantt fig done")

# ---------- Fig 3: split feasibility heatmap (min empty ferries) ----------
grid=np.full((8,8),np.nan)
for key,v in cost.items():
    a,b,c=map(int,key.strip("()").split(","))
    grid[b,a]=v["empty"]  # row=B, col=A
fig,ax=plt.subplots(figsize=(7.2,5.6))
import matplotlib.colors as mc
cmap=mc.ListedColormap(["#2ca02c","#ffd24d","#ff8c42","#e2574c","#9c2b2b"])
bounds=[-0.5,0.5,1.5,2.5,3.5,4.5]; norm=mc.BoundaryNorm(bounds,cmap.N)
masked=np.ma.masked_invalid(grid)
im=ax.imshow(masked,cmap=cmap,norm=norm,origin="lower",aspect="equal")
for b in range(8):
    for a in range(8):
        if a+b<=7 and not np.isnan(grid[b,a]):
            ax.text(a,b,int(grid[b,a]),ha="center",va="center",fontsize=10,
                    color="white" if grid[b,a]>=2 else "black",fontweight="bold")
        elif a+b>7:
            ax.text(a,b,"·",ha="center",va="center",fontsize=10,color="#bbbbbb")
ax.set_xticks(range(8)); ax.set_yticks(range(8))
ax.set_xticklabels([f"A={i}" for i in range(8)]); ax.set_yticklabels([f"B={i}" for i in range(8)])
ax.set_xlabel("Drones initially at A"); ax.set_ylabel("Drones initially at B   (C = 7 − A − B)")
ax.set_title("Minimum empty repositioning flights for each 7-drone deployment\n(green = 0 ferries; cell · means A+B>7)")
# highlight (3,2,2): A=3 col, B=2 row
ax.add_patch(plt.Rectangle((3-0.5,2-0.5),1,1,fill=False,edgecolor="black",lw=3))
ax.text(3,2.0,"",ha="center")
ax.annotate("recommended (3,2,2)",xy=(3,2),xytext=(4.6,5.4),arrowprops=dict(arrowstyle="->",color="black",lw=1.5),fontsize=10,fontweight="bold")
cb=fig.colorbar(im,ticks=[0,1,2,3,4],ax=ax)
cb.ax.set_yticklabels(["0","1","2","3","4+"])
cb.set_label("min. empty ferry flights")
fig.tight_layout(); fig.savefig("figs/heatmap.pdf"); fig.savefig("figs/heatmap.png",dpi=150); plt.close(fig)
print("heatmap fig done")

# ---------- Fig 4: flight time & battery fraction vs payload ----------
fast={0:25.0,2:24.5,4:24.0,5:23.0,8:21.0,10:20.0}; testp=[0,2,4,5,8,10]
def vfast(p):
    if p in fast: return fast[p]
    for i in range(len(testp)-1):
        a,b=testp[i],testp[i+1]
        if a<=p<=b: return fast[a]+(fast[b]-fast[a])*(p-a)/(b-a)
def T_end(p,v):
    x=v-25.0; return 4.0-0.2495*p-0.1912*x-0.003895*p*p+0.007485*p*x+0.008688*x*x
dist={("A","B"):20,("B","C"):15,("C","A"):8}
ps=np.linspace(0,10,101)
fig,(axA,axB)=plt.subplots(1,2,figsize=(9.5,3.8))
cols={"A–B (20 km)":"#1f77b4","B–C (15 km)":"#2ca02c","C–A (8 km)":"#d62728"}
for (o,d),dkm in dist.items():
    tau=[dkm/vfast(p)*60 for p in ps]
    axA.plot(ps,tau,lw=2,color=cols[f"{o}–{d} ({dkm} km)"],label=f"{o}–{d} ({dkm} km)")
axA.set_xlabel("payload p (kg)"); axA.set_ylabel("flight time τ=d/v(p) (min)")
axA.set_title("(a) Flight time vs payload"); axA.legend(fontsize=9); axA.set_xlim(0,10)
for (o,d),dkm in dist.items():
    fr=[(dkm/vfast(p))/T_end(p,vfast(p)) for p in ps]
    axB.plot(ps,fr,lw=2,color=cols[f"{o}–{d} ({dkm} km)"],label=f"{o}–{d}")
axB.axhline(0.8,ls="--",color="black",lw=1.2); axB.text(0.2,0.81,"80% battery cap",fontsize=9)
axB.set_xlabel("payload p (kg)"); axB.set_ylabel("battery fraction τ / T(p,v)")
axB.set_title("(b) Battery consumed per leg (all < 52.2%)"); axB.legend(fontsize=9); axB.set_xlim(0,10); axB.set_ylim(0,0.9)
fig.tight_layout(); fig.savefig("figs/flightmodel.pdf"); fig.savefig("figs/flightmodel.png",dpi=150); plt.close(fig)
print("flightmodel fig done")
