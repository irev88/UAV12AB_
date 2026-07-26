import math, os
from core import reproduce6 as R
from core.paths import FIGURES
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Patch
Q = {r: [0]*10 for r in R.ROUTES}
for h, lst in R.ORDERS.items():
    for o, d, W in lst:
        Q[(o, d)][h-8] = W
bbr = {r: R.pack(r[0], r[1], Q[r]) for r in R.ROUTES}
st, t, xinit, z, y, S, feas = R.build_and_solve(bbr, fix_total=6, objective="early")
init = {c: int(round(xinit[c].value())) for c in R.CENT}
flights = [dict(kind="L", o=sh["o"], d=sh["d"], p=sh["p"], dep=t*R.DT,
                arr=t*R.DT+sh["tau"], ready=t*R.DT+sh["tau"]+R.SWAP)
           for s, sh in enumerate(S) for t in feas[s]
           if z[(s, t)].value() and z[(s, t)].value() > 0.5]
for (o, d), dkm in R.DIST.items():
    tau0 = math.ceil(dkm/25.0*3600)
    for t in range(0, (R.HORIZON-tau0)//R.DT + 1):
        if y[(o, d, t)].value() and y[(o, d, t)].value() > 0.5:
            flights.append(dict(kind="E", o=o, d=d, p=0, dep=t*R.DT,
                                arr=t*R.DT+tau0, ready=t*R.DT+tau0+R.SWAP))
chains, sc = R.chain(init, flights)
rc = {("A","B"):"#1f77b4",("B","A"):"#aec7e8",("B","C"):"#2ca02c",
      ("C","B"):"#98df8a",("C","A"):"#d62728",("A","C"):"#ff9896"}
fig, ax = plt.subplots(figsize=(11, 4.6))
for k in sorted(chains):
    yv = k+1
    for j in chains[k]:
        f = flights[j]; x0 = 8+f["dep"]/3600; x1 = 8+f["arr"]/3600
        col = "#888888" if f["kind"] == "E" else rc[(f["o"], f["d"])]
        ax.broken_barh([(x0, x1-x0)], (yv-0.38, 0.76), facecolors=col,
                       edgecolor="black", lw=0.4, alpha=0.92)
ax.set_yticks(range(1, 7))
ax.set_yticklabels([f"Drone {i} (home {sc[i-1]})" for i in range(1, 7)])
ax.set_xlim(8, 19.1); ax.set_xticks(range(8, 20))
ax.set_xticklabels([f"{h:02d}:00" for h in range(8, 20)])
ax.invert_yaxis(); ax.set_xlabel("Clock time")
ax.set_title("Verified 6-drone consolidated schedule (initial (3,2,1); 79 loads + 1 ferry)")
ax.legend(handles=[Patch(facecolor=rc[k], edgecolor="black", label=f"{k[0]}->{k[1]}") for k in rc]
          + [Patch(facecolor="#888888", edgecolor="black", label="ferry")],
          ncol=7, fontsize=8, loc="upper center", bbox_to_anchor=(0.5, -0.13))
fig.tight_layout(); (FIGURES / "figs2").mkdir(parents=True, exist_ok=True)
fig.savefig(FIGURES / "figs2" / "gantt6.pdf"); fig.savefig(FIGURES / "figs2" / "gantt6.png", dpi=150)
print("gantt6 written; init", init, "loaded", sum(1 for f in flights if f['kind']=='L'),
      "ferry", sum(1 for f in flights if f['kind']=='E'))
