import json, math
from core import build_milp as B
from collections import defaultdict

prob,status,obj,dt,xinit,I,z,y=B.build(fixed_init={'A':3,'B':2,'C':2},time_limit=120,objective='empty')
print("status",status,"obj(empty)",obj,"time",round(dt,1),"s")
CENT=B.CENT; S=B.S; DT=B.DT; NSLOT=B.NSLOT
def hm(sec):  # seconds after 08:00 -> HH:MM:SS clock
    tot=8*3600+sec; return f"{tot//3600:02d}:{(tot%3600)//60:02d}:{tot%60:02d}"
def ready_slot(dep,tau): return math.ceil((dep*DT+tau+30)/DT)

init={c:int(round(xinit[c].value())) for c in CENT}
# collect arcs as list of (u_node, v_node, label, dep_sec, arr_sec, payload, kind)
arcs=defaultdict(list)  # u -> list of [v, used, label, meta]
loaded_flights=[]
for s in range(len(S)):
    for t in B.feas[s]:
        v=z[(s,t)]
        if v.value() and v.value()>0.5:
            sh=S[s]; rs=ready_slot(t,sh['tau'])
            u=(sh['o'],t); w=(sh['d'],rs)
            arcs[u].append([w,1,f"L{s}",dict(dep=t*DT,arr=t*DT+sh['tau'],p=sh['p'],
                        o=sh['o'],d=sh['d'],deadline=sh['e'],sid=s)])
            loaded_flights.append(dict(sid=s,route=f"{sh['o']}->{sh['d']}",payload=sh['p'],
                dep=t*DT,arr=t*DT+sh['tau'],deadline=sh['e']))
# empty arcs
empty_flights=[]
for (o,d),(tau0,ts) in B.EMPTY.items():
    for t in ts:
        v=y[(o,d,t)]
        val=int(round(v.value())) if v.value() else 0
        for _ in range(val):
            rs=ready_slot(t,tau0)
            arcs[(o,t)].append([(d,rs),1,f"E{o}{d}",dict(dep=t*DT,arr=t*DT+tau0,p=0,o=o,d=d)])
            empty_flights.append(dict(route=f"{o}->{d}",dep=t*DT,arr=t*DT+tau0))
# outflow count per (c,t)
outflow=defaultdict(int)
for u,lst in arcs.items():
    for w,used,lab,meta in lst: outflow[u]+=used
# wait arcs (c,t)->(c,t+1): flow = I[c,t]-outflow(c,t)
for c in CENT:
    for t in range(NSLOT):
        Iv=I[(c,t)].value() or 0
        wf=Iv-outflow.get((c,t),0)
        wf=int(round(wf))
        for _ in range(wf):
            arcs[(c,t)].append([(c,t+1),1,"WAIT",dict(dep=t*DT,arr=(t+1)*DT,o=c,d=c)])
# source and sink
SRC=('SRC',-1); SNK=('SNK',NSLOT+1)
for c in CENT:
    for _ in range(init[c]): arcs[SRC].append([(c,0),1,"START",dict(o=c,d=c)])
    Iv=int(round(I[(c,NSLOT)].value() or 0))
    for _ in range(Iv): arcs[(c,NSLOT)].append([SNK,1,"END",dict(o=c,d=c)])

# verify conservation
def indeg(node):
    tot=0
    for u,lst in arcs.items():
        for w,used,lab,meta in lst:
            if w==node: tot+=used
    return tot
def outdeg(node):
    return sum(used for w,used,lab,meta in arcs.get(node,[]))
# decompose 7 paths
paths=[]
total_source=sum(init.values())
for _ in range(total_source):
    node=SRC; path=[]
    while node!=SNK:
        lst=arcs.get(node)
        # pick first available arc with used>0
        chosen=None
        for entry in lst:
            if entry[1]>0: chosen=entry; break
        if chosen is None: 
            print("STUCK at",node); break
        chosen[1]-=1
        w,used,lab,meta=chosen
        path.append((node,w,lab,meta))
        node=w
    paths.append(path)
print("Decomposed",len(paths),"drone paths")
print("Loaded flights:",len(loaded_flights)," Empty:",len(empty_flights))
# verify all loaded covered
assert len(loaded_flights)==96, len(loaded_flights)

# Build per-drone summary
drone_rows=[]
for i,p in enumerate(paths):
    flights=[(lab,meta) for (u,w,lab,meta) in p if lab.startswith("L") or lab.startswith("E")]
    drone_rows.append((i+1,flights))

# print per-drone schedule
import collections
print("\n================= FINALIZED SCHEDULE (A=3,B=2,C=2), 7 drones =================")
for i,fl in drone_rows:
    start=[meta for (u,w,lab,meta) in paths[i-1] if lab=="START"][0]['o']
    nload=sum(1 for lab,m in fl if lab.startswith("L"))
    nempty=sum(1 for lab,m in fl if lab.startswith("E"))
    print(f"\n--- Drone {i} (starts at {start}; {nload} loaded, {nempty} empty) ---")
    for lab,m in fl:
        kind="DELIVER" if lab.startswith("L") else "REPOSITION(empty)"
        print(f"   {hm(m['dep'])} -> {hm(m['arr'])}  {m['o']}->{m['d']}  {m['p']:>2}kg  {kind}  deadline {hm(m['deadline']) if 'deadline' in m else '--'}")

# save data for report
out=dict(init=init,n_loaded=len(loaded_flights),n_empty=len(empty_flights),
         loaded=sorted(loaded_flights,key=lambda x:(x['dep'],x['route'])),
         empty=sorted(empty_flights,key=lambda x:x['dep']))
# per-drone
pd=[]
for i,fl in drone_rows:
    start=[meta for (u,w,lab,meta) in paths[i-1] if lab=="START"][0]['o']
    pd.append(dict(drone=i,start=start,
        flights=[dict(kind='L' if lab.startswith('L') else 'E',o=m['o'],d=m['d'],p=m['p'],
                      dep=m['dep'],arr=m['arr'],deadline=m.get('deadline')) for lab,m in fl]))
out['drones']=pd
json.dump(out,open("schedule_322.json","w"),indent=1)
# utilization
tot_loaded_sec=sum(f['arr']-f['dep'] for f in loaded_flights)
tot_empty_sec=sum(f['arr']-f['dep'] for f in empty_flights)
window=11*3600+30
print("\n=== STATS ===")
print("Fleet:",sum(init.values())," init",init)
print("Loaded flight total (min):",round(tot_loaded_sec/60,2))
print("Empty flight total (min):",round(tot_empty_sec/60,2))
print("Loaded utilization vs 7*660.25:",round(100*tot_loaded_sec/60/(7*window/60),1),"%")
print("Empty+swap overhead:",round(tot_empty_sec/60 + (96-7)*30/60,1),"min")
# deadline check
viol=[f for f in loaded_flights if f['arr']>f['deadline']]
print("Deadline violations:",len(viol))
