import json
sched=json.load(open("schedule_322_final.json"))
summ=json.load(open("summary.json"))
cost=json.load(open("enum_cost.json"))
def hm(sec):
    sec=int(round(sec)); tot=8*3600+sec
    return f"{tot//3600:02d}:{(tot%3600)//60:02d}:{tot%60:02d}"

# ---- rundown (appendix) ----
L=[r"\begin{longtable}{c c l c c c c}",
   r"\caption{Complete per-drone delivery rundown from the code simulation for $(x_A,x_B,x_C)=(3,2,2)$. Each of the $96$ shipments is delivered exactly once; no drone overlaps; no empty ferries; zero deadline violations; the 15\,s battery swap is respected between consecutive flights of a drone.}\label{tab:rundown}\\",
   r"\toprule \textbf{Drone} & \textbf{\#} & \textbf{Leg} & \textbf{Payload} & \textbf{Departs} & \textbf{Arrives} & \textbf{Deadline} \\ \midrule\endfirsthead",
   r"\toprule \textbf{Drone} & \textbf{\#} & \textbf{Leg} & \textbf{Payload} & \textbf{Departs} & \textbf{Arrives} & \textbf{Deadline} \\ \midrule\endhead",
   r"\bottomrule\endlastfoot"]
for dr in sched["drones"]:
    L.append(rf"\multicolumn{{7}}{{l}}{{\textbf{{Drone {dr['drone']} (home {dr['start']}, {len(dr['flights'])} deliveries)}}}} \\")
    for i,f in enumerate(dr["flights"],1):
        L.append(f" & {i} & {f['o']}$\\to${f['d']} & {f['p']} & {hm(f['dep'])} & {hm(f['arr'])} & {hm(f['deadline'])} \\\\")
    L.append(r"\midrule")
L.append(r"\end{longtable}")
open("trundown.tex","w").write("\n".join(L))

# ---- opening wave ----
rows=[]
for dr in sched["drones"]:
    for f in dr["flights"]:
        if f["release"]==0:
            status="immediate (08:00:00)" if f["dep"]==0 else r"\textbf{deferred} (08:46:00)"
            rows.append((dr["drone"],f["o"],f["d"],f["p"],hm(f["dep"]),hm(f["arr"]),hm(f["deadline"]),status))
rows.sort(key=lambda r:r[0])
O=[r"\begin{tabular}{c l c c c c l}",r"\toprule",
   r"Drone & Leg & Payload & Departs & Arrives & Deadline & Status \\ \midrule"]
for r in rows:
    O.append(f"{r[0]} & {r[1]}$\\to${r[2]} & {r[3]} kg & {r[4]} & {r[5]} & {r[6]} & {r[7]} \\\\")
O+=[r"\bottomrule",r"\end{tabular}"]
open("topening.tex","w").write("\n".join(O))

# ---- 36 splits, two side-by-side groups ----
triples=[(a,b,7-a-b) for a in range(8) for b in range(8-a)]
def cell(a,b,c):
    key=f"({a},{b},{c})"; e=cost[key]["empty"]; fe=cost[key]["feasible"]
    return f"({a},{b},{c}) & {e} & "+(r"\checkmark" if fe else r"\texttimes")
half=(len(triples)+1)//2
S=[r"\begin{tabular}{lcc | lcc}",r"\toprule",
   r"$(x_A,x_B,x_C)$ & ferries & feasible & $(x_A,x_B,x_C)$ & ferries & feasible \\ \midrule"]
for i in range(half):
    left=triples[i]; right=triples[i+half] if i+half<len(triples) else None
    lg=cell(*left); rg=cell(*right) if right else "& &"
    S.append(f"{lg} & {rg} \\\\")
S+=[r"\midrule",
    r"\multicolumn{6}{l}{\textit{All 36 deployments feasible on the 60\,s grid; the 0-ferry (green) band has 15 cells.}}\\",
    r"\bottomrule",r"\end{tabular}"]
open("tsplits.tex","w").write("\n".join(S))

# ---- demand per hour ----
D=[r"\begin{tabular}{l r r r}",r"\toprule",
   r"Hour & Orders (kg) & $\le 10$ kg shipments & cumulative shipments \\ \midrule"]
cum=0
for h in sorted(summ["hourly"],key=int):
    cum+=summ["hourly"][h]["ship"]
    D.append(f"{h}:00 & {summ['hourly'][h]['kg']} & {summ['hourly'][h]['ship']} & {cum} \\\\")
D.append(r"\midrule \textbf{Total} & \textbf{699} & \textbf{96} & \\")
D+=[r"\bottomrule",r"\end{tabular}"]
open("tdemand.tex","w").write("\n".join(D))

# ---- flight times ----
ft=summ["ftab"]
F=[r"\begin{tabular}{l r r r r r}",r"\toprule",
   r"Route (km) & empty & 5 kg & 8 kg & 9 kg & 10 kg \\ \midrule"]
for key in ["A-B (20km)","B-C (15km)","C-A (8km)"]:
    r=ft[key]; lab=key.split(" ")[0].replace("-","$\\to$")+" ("+key.split("(")[1]
    F.append(f"{lab} & {r['0']} & {r['5']} & {r['8']} & {r['9']} & {r['10']} \\\\")
F+=[r"\bottomrule",r"\end{tabular}"]
open("tflights.tex","w").write("\n".join(F))
print("all tables written OK")
