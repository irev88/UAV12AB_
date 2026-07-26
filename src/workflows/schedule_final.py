import json, math
from core import build_milp as B
from collections import defaultdict, deque
import sys; sys.setrecursionlimit(200000)
prob,status,obj,dt,xinit,I,z,y=B.build(fixed_init={'A':3,'B':2,'C':2},time_limit=180,objective='early')
CENT=B.CENT; S=B.S; DT=B.DT
def hm(sec):
    tot=8*3600+int(round(sec)); return f"{tot//3600:02d}:{(tot%3600)//60:02d}:{tot%60:02d}"
init={c:int(round(xinit[c].value())) for c in CENT}
F=[]
for s in range(len(S)):
    for t in B.feas[s]:
        v=z[(s,t)]
        if v.value() and v.value()>0.5:
            sh=S[s]
            F.append(dict(o=sh['o'],d=sh['d'],p=sh['p'],dep=t*DT,arr=t*DT+sh['tau'],ready=t*DT+sh['tau']+30,deadline=sh['e'],release=sh['r'],sid=s))
nE=int(round(sum((v.value() or 0) for v in y.values())))
print("status",status," loaded",len(F)," empty",nE," init",init," time",round(dt,1),"s")
# verify inventory nonneg forward
def rslot(dep,tau): return math.ceil((dep+tau+30)/DT)
inflow=defaultdict(int); outflow=defaultdict(int)
for f in F:
    outflow[(f['o'],f['dep']//DT)]+=1
    inflow[(f['d'],rslot(f['dep'],f['arr']-f['dep']))]+=1
inv=dict(init); neg=0
for t in range(0,661):
    for c in CENT:
        if inv[c]<outflow.get((c,t),0)-1e-9: neg+=1
        inv[c]=inv[c]-outflow.get((c,t),0)+inflow.get((c,t+1),0)
print("Negative-inventory events:",neg," final inv:",inv)
# Hopcroft-Karp chaining
tokens=[]
for c in CENT:
    for _ in range(init[c]): tokens.append((c,0,'INIT',None))
for i,f in enumerate(F): tokens.append((f['d'],f['ready'],'ARR',i))
nLk=len(tokens); nR=len(F)
by_origin=defaultdict(list)
for j,f in enumerate(F): by_origin[f['o']].append(j)
adj=[[] for _ in range(nLk)]
for ti,(c,rt,kind,fi) in enumerate(tokens):
    for j in by_origin[c]:
        if rt<=F[j]['dep']: adj[ti].append(j)
pairU=[-1]*nLk; pairV=[-1]*nR; dist=[0]*nLk; INF=10**9
def bfs():
    dq=deque(); found=False
    for u in range(nLk):
        if pairU[u]==-1: dist[u]=0; dq.append(u)
        else: dist[u]=INF
    while dq:
        u=dq.popleft()
        for v in adj[u]:
            pu=pairV[v]
            if pu==-1: found=True
            elif dist[pu]==INF: dist[pu]=dist[u]+1; dq.append(pu)
    return found
def dfs(u):
    for v in adj[u]:
        pu=pairV[v]
        if pu==-1 or (dist[pu]==dist[u]+1 and dfs(pu)):
            pairU[u]=v; pairV[v]=u; return True
    dist[u]=INF; return False
mt=0
while bfs():
    for u in range(nLk):
        if pairU[u]==-1 and dfs(u): mt+=1
print("Matching:",mt)
assert mt==96
pred=[None]*nR
for u in range(nLk):
    if pairU[u]!=-1:
        v=pairU[u]; c,rt,kind,fi=tokens[u]
        pred[v]='INIT' if kind=='INIT' else fi
init_chains={}; ci=0
for u in range(nLk):
    if tokens[u][2]=='INIT': init_chains[u]=ci; ci+=1
def root(fj):
    cur=fj; seen=set()
    while pred[cur]!='INIT':
        cur=pred[cur]
        assert cur not in seen; seen.add(cur)
    for u in range(nLk):
        if tokens[u][2]=='INIT' and pairU[u]==cur: return init_chains[u],tokens[u][0]
chains=defaultdict(list); startc={}
for j in range(nR):
    r,sc=root(j); chains[r].append(j); startc[r]=sc
for r in chains: chains[r].sort(key=lambda j:F[j]['dep'])
# verify
for r,ch in chains.items():
    rt=0; cc=startc[r]
    for j in ch:
        f=F[j]; assert f['o']==cc and f['dep']>=rt-1e-6 and f['arr']<=f['deadline']
        rt=f['ready']; cc=f['d']
order=sorted(chains)
out=dict(init=init,fleet=7,n_loaded=96,n_empty=nE,util_loaded_min=round(sum(f['arr']-f['dep'] for f in F)/60,2),drones=[])
print("\n===== FINALIZED 7-DRONE SCHEDULE (A,B,C)=(3,2,2) =====")
for k,r in enumerate(order):
    ch=chains[r]; sc=startc[r]
    print(f"\nDrone {k+1} (home {sc}, {len(ch)} flights)")
    rows=[]
    for j in ch:
        f=F[j]
        print(f"   {hm(f['dep'])} -> {hm(f['arr'])}  {f['o']}->{f['d']} {f['p']:>2}kg due {hm(f['deadline'])}")
        rows.append(dict(o=f['o'],d=f['d'],p=f['p'],dep=f['dep'],arr=f['arr'],deadline=f['deadline'],sid=f['sid'],release=f['release']))
    out['drones'].append(dict(drone=k+1,start=sc,n=len(ch),flights=rows))
viol=[f for f in F if f['arr']>f['deadline']]
print("\nViolations:",len(viol)," utilization:",round(100*(sum(f['arr']-f['dep'] for f in F)/60)/(7*660.25),1),"%")
wave=sorted([f for f in F if f['dep']==0],key=lambda f:(f['o'],f['d']))
print("\n08:00:00 opening wave:",len(wave),"flights")
for f in wave: print("   ",f['o']+"->"+f['d'],f['p'],"kg ->",hm(f['arr']),"due",hm(f['deadline']))
# which 08:00 shipment is deferred?
eight=[(o,d,W) for (o,d,W) in [('A','B',20),('B','C',18),('C','A',2),('A','C',5),('C','B',10),('B','A',8)]]
print("\nAll 08:00 shipments & their actual departure:")
for f in sorted([f for f in F if f['release']==0],key=lambda f:f['dep']):
    print("   ",f['o']+"->"+f['d'],f['p'],"kg dep",hm(f['dep']),"arr",hm(f['arr']),"due",hm(f['deadline']))
json.dump(out,open("schedule_322_final.json","w"),indent=1)
chron=sorted(F,key=lambda f:(f['dep'],f['o'],f['d']))
json.dump([dict(sid=f['sid'],route=f"{f['o']}->{f['d']}",p=f['p'],dep=hm(f['dep']),arr=hm(f['arr']),due=hm(f['deadline'])) for f in chron],open("loaded_chron_final.json","w"),indent=1)
print("\nSaved schedule_322_final.json, loaded_chron_final.json")
