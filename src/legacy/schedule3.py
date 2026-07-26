import json, math
from core import build_milp as B
from collections import defaultdict, deque
prob,status,obj,dt,xinit,I,z,y=B.build(fixed_init={'A':3,'B':2,'C':2},time_limit=120,objective='empty')
CENT=B.CENT; S=B.S; DT=B.DT
def hm(sec):
    tot=8*3600+int(round(sec)); return f"{tot//3600:02d}:{(tot%3600)//60:02d}:{tot%60:02d}"
init={c:int(round(xinit[c].value())) for c in CENT}
# chosen loaded flights
F=[]
for s in range(len(S)):
    for t in B.feas[s]:
        v=z[(s,t)]
        if v.value() and v.value()>0.5:
            sh=S[s]
            F.append(dict(o=sh['o'],d=sh['d'],p=sh['p'],dep=t*DT,arr=t*DT+sh['tau'],
                          ready=t*DT+sh['tau']+30,deadline=sh['e'],sid=s,
                          release=sh['r']))
nE=int(round(sum(v.value() for v in y.values() if v.value())))
print("loaded",len(F),"empty",nE,"init",init)
assert len(F)==96

# tokens: 7 initial + 96 arrivals
tokens=[]  # (centre, ready, kind, flight_index_or_None)
for c in CENT:
    for _ in range(init[c]): tokens.append((c,0,'INIT',None))
for i,f in enumerate(F): tokens.append((f['d'],f['ready'],'ARR',i))
nL=len(tokens); nR=len(F)
# adjacency token -> flights it can precede
adj=[[] for _ in range(nL)]
# index flights by origin for speed
by_origin=defaultdict(list)
for j,f in enumerate(F): by_origin[f['o']].append(j)
for ti,(c,rt,kind,fi) in enumerate(tokens):
    for j in by_origin[c]:
        if rt<=F[j]['dep']:
            adj[ti].append(j)
# Hopcroft-Karp
pairU=[-1]*nL; pairV=[-1]*nR; dist=[0]*nL
INF=10**9
def bfs():
    dq=deque(); found=False
    for u in range(nL):
        if pairU[u]==-1: dist[u]=0; dq.append(u)
        else: dist[u]=INF
    while dq:
        u=dq.popleft()
        for v in adj[u]:
            pu=pairV[v]
            if pu==-1: found=True
            elif dist[pu]==INF:
                dist[pu]=dist[u]+1; dq.append(pu)
    return found
def dfs(u):
    for v in adj[u]:
        pu=pairV[v]
        if pu==-1 or (dist[pu]==dist[u]+1 and dfs(pu)):
            pairU[u]=v; pairV[v]=u; return True
    dist[u]=INF; return False
matching=0
import sys; sys.setrecursionlimit(100000)
while bfs():
    for u in range(nL):
        if pairU[u]==-1 and dfs(u): matching+=1
print("Matching size:",matching,"(need 96)")
assert matching==96
# predecessor of each flight: which token precedes it
pred=[None]*nR  # flight index -> predecessor flight index or 'INIT'
init_token_centre={}
for u in range(nL):
    if pairU[u]!=-1:
        v=pairU[u]; c,rt,kind,fi=tokens[u]
        if kind=='INIT': pred[v]='INIT'
        else: pred[v]=fi
# build chains: trace each flight back to its INIT
chain_id=[None]*nR
# map INIT tokens to chain indices
init_chains={}
ci=0
for u in range(nL):
    c,rt,kind,fi=tokens[u]
    if kind=='INIT':
        init_chains[u]=ci; ci+=1
# for each flight find root init token
def root_init(flight_idx):
    seen=set(); cur=flight_idx
    while pred[cur]!='INIT':
        cur=pred[cur]
        if cur in seen: raise Exception("cycle")
        seen.add(cur)
    # find which INIT token matched to cur
    for u in range(nL):
        if tokens[u][3] is None and tokens[u][2]=='INIT' and pairU[u]==cur:
            return init_chains[u], tokens[u][0]
    raise Exception("no init")
chains=defaultdict(list); start_centre={}
for j in range(nR):
    ci,sc=root_init(j)
    chains[ci].append(j); start_centre[ci]=sc
# sort each chain by dep
for ci in chains: chains[ci].sort(key=lambda j:F[j]['dep'])
# verify timing & coverage
allok=True
for ci,ch in chains.items():
    rt=0; curc=start_centre[ci]
    for j in ch:
        f=F[j]
        if f['o']!=curc: allok=False; print("centre mismatch drone",ci,f)
        if f['dep']<rt-1e-6: allok=False; print("time mismatch drone",ci,f, "ready",hm(rt),"dep",hm(f['dep']))
        rt=f['ready']; curc=f['d']
allflights=sorted(j for ch in chains.values() for j in ch)
assert allflights==list(range(96))
print("Chains:",len(chains)," timing valid:",allok," coverage:96 OK")

# Build output
order=sorted(chains.keys())
out=dict(init=init,fleet=7,n_loaded=96,n_empty=nE,drones=[])
print("\n========== FINALIZED 7-DRONE SCHEDULE : (A,B,C)=(3,2,2), 0 ferries ==========")
for k,ci in enumerate(order):
    ch=chains[ci]; sc=start_centre[ci]
    print(f"\nDrone {k+1}  (home {sc}; {len(ch)} deliveries)")
    rows=[]
    for j in ch:
        f=F[j]
        print(f"    {hm(f['dep'])} -> {hm(f['arr'])}  {f['o']}->{f['d']}  {f['p']:>2} kg  due {hm(f['deadline'])}")
        rows.append(dict(o=f['o'],d=f['d'],p=f['p'],dep=f['dep'],arr=f['arr'],ready=f['ready'],
                         deadline=f['deadline'],sid=f['sid'],release=f['release']))
    out['drones'].append(dict(drone=k+1,start=sc,n_loaded=len(ch),flights=rows))
viol=[f for f in F if f['arr']>f['deadline']]
totL=sum(f['arr']-f['dep'] for f in F); win=11*3600+30
print("\nDeadline violations:",len(viol))
print("Loaded flight total:",round(totL/60,2),"min ; utilization vs 7x660.25:",round(100*(totL/60)/(7*win/60),1),"%")
json.dump(out,open("schedule_322.json","w"),indent=1)
chron=sorted(F,key=lambda f:(f['dep'],f['o'],f['d']))
json.dump([dict(sid=f['sid'],route=f"{f['o']}->{f['d']}",p=f['p'],dep=hm(f['dep']),arr=hm(f['arr']),due=hm(f['deadline'])) for f in chron],open("loaded_chron.json","w"),indent=1)
# opening wave (dep <= 08:00:00 + small): flights departing at 08:00:00
wave=sorted([f for f in F if f['dep']==0],key=lambda f:(f['o'],f['d']))
print("\n08:00:00 opening wave (",len(wave),"flights):")
for f in wave: print("   ",f['o']+"->"+f['d'],f['p'],"kg",hm(f['dep']),"->",hm(f['arr']),"due",hm(f['deadline']))
print("\nSaved schedule_322.json, loaded_chron.json")
