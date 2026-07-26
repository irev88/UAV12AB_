import json, math
from core import build_milp as B
from collections import defaultdict
prob,status,obj,dt,xinit,I,z,y=B.build(fixed_init={'A':3,'B':2,'C':2},time_limit=120,objective='empty')
CENT=B.CENT; S=B.S; DT=B.DT; NSLOT=B.NSLOT
def hm(sec):
    tot=8*3600+int(round(sec)); return f"{tot//3600:02d}:{(tot%3600)//60:02d}:{tot%60:02d}"
def rs(dep_slot,tau): return math.ceil((dep_slot*DT+tau+30)/DT)
init={c:int(round(xinit[c].value())) for c in CENT}

# Build the explicit list of flights (loaded + empty) chosen by the MILP
flights=[]  # each: id, kind, o, d, p, dep(sec), arr(sec), ready(sec), deadline
fid=0
for s in range(len(S)):
    for t in B.feas[s]:
        v=z[(s,t)]
        if v.value() and v.value()>0.5:
            sh=S[s]
            flights.append(dict(id=fid,kind='L',sid=s,o=sh['o'],d=sh['d'],p=sh['p'],
                dep=t*DT,arr=t*DT+sh['tau'],ready=t*DT+sh['tau']+30,deadline=sh['e']))
            fid+=1
for (o,d),(tau0,ts) in B.EMPTY.items():
    for t in ts:
        v=y[(o,d,t)]; val=int(round(v.value())) if v.value() else 0
        for _ in range(val):
            flights.append(dict(id=fid,kind='E',o=o,d=d,p=0,dep=t*DT,arr=t*DT+tau0,ready=t*DT+tau0+30,deadline=None))
            fid+=1
nL=sum(1 for f in flights if f['kind']=='L'); nE=sum(1 for f in flights if f['kind']=='E')
print("Flights chosen: loaded",nL,"empty",nE," init",init)

# ---- Reconstruct drone chains via bipartite matching (robust) ----
# Token = (centre, ready_time). Initial tokens from init.
# A flight f can follow a token (c,rt) iff c==f.o and rt<=f.dep.
# Build assignment as a min-cost flow / greedy with backtracking-safe matching.
# We process flights sorted by dep; use a max-flow on (token -> flight) bipartite graph.
# Simpler & exact: model as assignment via networkx-free Hopcroft, but instances small -> use greedy best-fit then verify; if fails, MILP chain.
flights_sorted=sorted(flights,key=lambda f:(f['dep'],f['id']))
tokens={c:[] for c in CENT}
for c in CENT:
    for _ in range(init[c]): tokens[c].append(0)  # ready at 08:00:00
chain_of={}  # flight id -> drone chain index
drone_chains=[]  # list of lists of flight ids
# best-fit: among tokens at f.o with ready<=dep, pick the one with LARGEST ready (keeps early tokens free)
import heapq
# use sorted lists
for f in flights_sorted:
    o=f['o']; dep=f['dep']
    pool=tokens[o]
    # candidates ready<=dep
    best_i=None;best_val=-1
    for i,rt in enumerate(pool):
        if rt<=dep and rt>best_val: best_val=rt;best_i=i
    if best_i is None:
        print("GREEDY FAIL at flight",f); raise SystemExit
    pool.pop(best_i)
    # assign to a drone chain: continue the chain that this token belonged to
    tokens[f['d']].append(f['ready'])
# The above only checks feasibility of chaining, not drone identity. To get identities, redo with token->chain tracking.
# Redo with chain tracking:
tokens={c:[] for c in CENT}  # each entry: (ready_time, chain_index)
for ci,c in enumerate(CENT):
    for _ in range(init[c]):
        tokens[c].append((0,ci))
for ci in range(sum(init.values())): drone_chains.append([])
for f in flights_sorted:
    o=f['o']; dep=f['dep']; pool=tokens[o]
    best_i=None;best_val=-1
    for i,(rt,ci) in enumerate(pool):
        if rt<=dep and rt>best_val: best_val=rt;best_i=i
    rt,ci=pool.pop(best_i)
    drone_chains[ci].append(f['id'])
    tokens[f['d']].append((f['ready'],ci))
fmap={f['id']:f for f in flights}
# verify each chain timing
ok=True
for ci,ch in enumerate(drone_chains):
    cur=None;rt=0
    for fidc in ch:
        f=fmap[fidc]
        if cur is not None and f['o']!=cur: ok=False; print("chain",ci,"centre mismatch")
        if f['dep']<rt-1e-6: ok=False; print("chain",ci,"time mismatch",f)
        cur=f['d']; rt=f['ready']
print("Chain timing valid:",ok)
# verify all loaded covered exactly once
allids=[fidc for ch in drone_chains for fidc in ch]
assert sorted(allids)==sorted(fmap.keys()), "coverage mismatch"
print("All",len(allids),"flights assigned to",len(drone_chains),"drones; coverage OK")

# ---- Print & save schedule ----
def centre_start(ci):
    # find initial centre of chain ci
    for c in CENT:
        for (rt,cii) in []:pass
    return None
# determine start centre per chain from first flight origin (or init)
start_map={}
used_init={c:0 for c in CENT}
# reconstruct start by replaying init assignment order is complex; infer from first flight origin if chain nonempty
for ci,ch in enumerate(drone_chains):
    if ch: start_map[ci]=fmap[ch[0]]['o']
    else: start_map[ci]='(idle)'
out=dict(init=init,fleet=sum(init.values()),n_loaded=nL,n_empty=nE,drones=[])
print("\n========== FINALIZED 7-DRONE SCHEDULE : initial (A,B,C)=(3,2,2) ==========")
for ci,ch in enumerate(drone_chains):
    nl=sum(1 for fidc in ch if fmap[fidc]['kind']=='L')
    ne=sum(1 for fidc in ch if fmap[fidc]['kind']=='E')
    sc=start_map[ci]
    print(f"\nDrone {ci+1}  (home {sc}; {nl} deliveries, {ne} repositioning)")
    rows=[]
    for fidc in ch:
        f=fmap[fidc]
        kind="DELIVER" if f['kind']=='L' else "ferry(empty)"
        dl=hm(f['deadline']) if f['deadline'] is not None else "--"
        print(f"    {hm(f['dep'])} -> {hm(f['arr'])}  {f['o']}->{f['d']}  {f['p']:>2} kg  {kind}  due {dl}")
        rows.append(dict(kind=f['kind'],o=f['o'],d=f['d'],p=f['p'],dep=f['dep'],arr=f['arr'],
                         ready=f['ready'],deadline=f['deadline'],sid=f.get('sid')))
    out['drones'].append(dict(drone=ci+1,start=sc,n_loaded=nl,n_empty=ne,flights=rows))
# deadline check
viol=[f for f in flights if f['kind']=='L' and f['arr']>f['deadline']]
print("\nDeadline violations:",len(viol))
totL=sum(f['arr']-f['dep'] for f in flights if f['kind']=='L')
totE=sum(f['arr']-f['dep'] for f in flights if f['kind']=='E')
win=11*3600+30
print("Loaded flight total:",round(totL/60,2),"min  Empty:",round(totE/60,2),"min")
print("Loaded utilization:",round(100*(totL/60)/(7*win/60),1),"%")
# per-hour throughput from loaded flights
json.dump(out,open("schedule_322.json","w"),indent=1)
# also chronological loaded table
chron=sorted([f for f in flights if f['kind']=='L'],key=lambda f:(f['dep'],f['o'],f['d']))
json.dump([dict(sid=f['sid'],route=f"{f['o']}->{f['d']}",p=f['p'],dep=hm(f['dep']),arr=hm(f['arr']),due=hm(f['deadline'])) for f in chron],
          open("loaded_chron.json","w"),indent=1)
print("Saved schedule_322.json and loaded_chron.json")
