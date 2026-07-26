import json, math
from collections import defaultdict, deque
from core import build_milp as B
from core.paths import SCHEDULES, FIGURES, REPORTS
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
from matplotlib.patches import Patch
INF=1e18
routes=[('A','B'),('B','C'),('C','B'),('B','A'),('A','C'),('C','A')]
q={r:[0]*10 for r in routes}
for h,lst in B.orders.items():
    for o,d,W in lst: q[(o,d)][h-8]=W
def tau(o,d,load): return B.flight_sec(o,d,load)
def pack(o,d,Q,mw):
    n=len(Q); dp=[[INF]*11 for _ in range(n+1)]; bp=[[None]*11 for _ in range(n+1)]; dp[0][0]=0.0
    for i in range(n):
        Qi=Q[i]
        for L in range(11):
            if dp[i][L]>=INF: continue
            xs=range(0,min(Qi,10-L)+1) if L>0 else [0]
            for x in xs:
                bem=[]; cadd=0.0
                if L>0:
                    bl=L+x
                    if x>0 and tau(o,d,bl)>3600-mw: continue
                    cadd=tau(o,d,bl); bem.append(dict(load=bl,hs=i-1,he=(i if x>0 else i-1)))
                rem=Qi-x
                for y in range(max(0,rem-10),min(rem,10)+1):
                    cadd2=tau(o,d,y) if y>0 else 0.0; bem2=list(bem)
                    if y>0: bem2.append(dict(load=y,hs=i,he=i))
                    Lp=rem-y; nc=dp[i][L]+cadd+cadd2
                    if nc<dp[i+1][Lp]-1e-9: dp[i+1][Lp]=nc; bp[i+1][Lp]=(L,bem2)
    bestL=min(range(11),key=lambda L:dp[n][L]+(tau(o,d,L) if L>0 else 0))
    curL=bestL; coll=[dict(load=curL,hs=n-1,he=n-1)] if curL>0 else []
    for i in range(n,0,-1):
        Lp,bem=bp[i][curL]; coll=bem+coll; curL=Lp
    return coll
MW=900
Sprime=[]
for (o,d) in routes:
    for b in pack(o,d,q[(o,d)],MW):
        Sprime.append(dict(o=o,d=d,p=b['load'],r=b['he']*3600,e=b['hs']*3600+7200,tau=tau(o,d,b['load'])))
B.set_custom_S(Sprime); B.setup_grid(60)
prob,status,obj,dt,xinit,I,z,y=B.build(fix_total=6,time_limit=300,objective='early')
init={c:int(round(xinit[c].value())) for c in B.CENT}
F=[dict(kind='L',o=sh['o'],d=sh['d'],p=sh['p'],dep=t*B.DT,arr=t*B.DT+sh['tau'],ready=t*B.DT+sh['tau']+30,deadline=sh['e'],release=sh['r'])
   for s,sh in enumerate(B.S) for t in B.feas[s] if z[(s,t)].value() and z[(s,t)].value()>0.5]
for (o,d),(tau0,ts) in B.EMPTY.items():
    for t in ts:
        v=y[(o,d,t)]; val=int(round(v.value())) if v.value() else 0
        for _ in range(val):
            F.append(dict(kind='E',o=o,d=d,p=0,dep=t*B.DT,arr=t*B.DT+tau0,ready=t*B.DT+tau0+30,deadline=None,release=None))
nL=sum(1 for f in F if f['kind']=='L'); nE=sum(1 for f in F if f['kind']=='E')
print("status",status,"init",init,"loaded",nL,"empty",nE)
# matching over ALL flights
tokens=[(c,0,'INIT',None) for c in B.CENT for _ in range(init[c])]
for i,f in enumerate(F): tokens.append((f['d'],f['ready'],'ARR',i))
nLk=len(tokens); nR=len(F)
byo=defaultdict(list)
for j,f in enumerate(F): byo[f['o']].append(j)
adj=[[] for _ in range(nLk)]
for ti,(c,rt,k,fi) in enumerate(tokens):
    for j in byo[c]:
        if rt<=F[j]['dep']: adj[ti].append(j)
pairU=[-1]*nLk; pairV=[-1]*nR; dist=[0]*nLk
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
import sys; sys.setrecursionlimit(200000)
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
print("matching",mt,"of",nR)
assert mt==nR
pred=[None]*nR
for u in range(nLk):
    if pairU[u]!=-1:
        v=pairU[u]; pred[v]='INIT' if tokens[u][2]=='INIT' else tokens[u][3]
ich={}; ci=0
for u in range(nLk):
    if tokens[u][2]=='INIT': ich[u]=ci; ci+=1
def root(fj):
    cur=fj; seen=set()
    while pred[cur]!='INIT':
        cur=pred[cur]; assert cur not in seen; seen.add(cur)
    for u in range(nLk):
        if tokens[u][2]=='INIT' and pairU[u]==cur: return ich[u],tokens[u][0]
chains=defaultdict(list); sc={}
for j in range(nR):
    r,s=root(j); chains[r].append(j); sc[r]=s
for r in chains: chains[r].sort(key=lambda j:F[j]['dep'])
allok=True
for r,ch in chains.items():
    rt=0; cc=sc[r]
    for j in ch:
        f=F[j]
        if f['o']!=cc or f['dep']<rt-1e-6: allok=False
        if f['kind']=='L' and f['arr']>f['deadline']+1e-6: allok=False
        rt=f['ready']; cc=f['d']
viol=[f for f in F if f['kind']=='L' and f['arr']>f['deadline']+1e-6]
totL=sum(f['arr']-f['dep'] for f in F if f['kind']=='L')
print("chains",len(chains),"valid",allok,"violations",len(viol),"util%",round(100*(totL/60)/(6*660.25),1))
def hm(s): s=int(round(s)); t=8*3600+s; return f"{t//3600:02d}:{(t%3600)//60:02d}:{t%60:02d}"
order=sorted(chains)
out=dict(init=init,fleet=6,mw=MW,n_loaded=nL,n_empty=nE,util=round(100*(totL/60)/(6*660.25),1),drones=[])
print("\n===== 6-DRONE CONSOLIDATED SCHEDULE (min dispatch window 900 s) =====")
for k,r in enumerate(order):
    ch=chains[r]; print(f"\nDrone {k+1} (home {sc[r]}, {len(ch)} legs)")
    rows=[]
    for j in ch:
        f=F[j]; tag="ferry" if f['kind']=='E' else "load"
        print(f"   {hm(f['dep'])}->{hm(f['arr'])} {f['o']}->{f['d']} {f['p']:>2}kg [{tag}]"+("" if f['kind']=='E' else f" due {hm(f['deadline'])}"))
        rows.append(dict(kind=f['kind'],o=f['o'],d=f['d'],p=f['p'],dep=f['dep'],arr=f['arr'],deadline=f['deadline'],release=f['release']))
    out['drones'].append(dict(drone=k+1,start=sc[r],n=len(ch),flights=rows))
json.dump(out,open(SCHEDULES / "consolidated6.json","w"),indent=1)
rc={("A","B"):"#1f77b4",("B","A"):"#aec7e8",("B","C"):"#2ca02c",("C","B"):"#98df8a",("C","A"):"#d62728",("A","C"):"#ff9896"}
fig,ax=plt.subplots(figsize=(11,4.6))
for k,r in enumerate(order):
    yv=k+1
    for j in chains[r]:
        f=F[j]; x0=8+f['dep']/3600; x1=8+f['arr']/3600
        col="#888888" if f['kind']=='E' else rc[(f['o'],f['d'])]
        ax.broken_barh([(x0,x1-x0)],(yv-0.38,0.76),facecolors=col,edgecolor="black",lw=0.4,alpha=0.92)
ax.set_yticks(range(1,7)); ax.set_yticklabels([f"Drone {i} (home {out['drones'][i-1]['start']})" for i in range(1,7)])
ax.set_xlim(8,19.1); ax.set_xticks(range(8,20)); ax.set_xticklabels([f"{h:02d}:00" for h in range(8,20)])
ax.set_xlabel("Clock time"); ax.set_ylim(0.3,6.7); ax.invert_yaxis()
ax.set_title("6-drone schedule WITH order consolidation (79 merged loads + 1 ferry): a block may carry two hours' cargo")
ax.legend(handles=[Patch(facecolor=rc[k],edgecolor="black",label=f"{k[0]}→{k[1]}") for k in rc]+[Patch(facecolor="#888888",edgecolor="black",label="ferry")],ncol=7,fontsize=8,loc="upper center",bbox_to_anchor=(0.5,-0.13))
fig.tight_layout(); fig.savefig(FIGURES / "figs2" / "gantt6.pdf"); fig.savefig(FIGURES / "figs2" / "gantt6.png",dpi=150); plt.close(fig)
L=[r"\begin{longtable}{c c l c c c}",
 r"\caption{Per-drone rundown of the 6-drone consolidated schedule (initial $(x_A,x_B,x_C)=(3,2,1)$; min dispatch window 900\,s). A leg may consolidate two consecutive hours' cargo, so loads are usually a full 10\,kg and there are only 79 loaded legs (+1 ferry) instead of 96.}\label{tab:rundown6}\\",
 r"\toprule \textbf{Drone} & \textbf{\#} & \textbf{Leg} & \textbf{Load} & \textbf{Departs} & \textbf{Arrives} \\ \midrule\endfirsthead",
 r"\toprule \textbf{Drone} & \textbf{\#} & \textbf{Leg} & \textbf{Load} & \textbf{Departs} & \textbf{Arrives} \\ \midrule\endhead",
 r"\bottomrule\endlastfoot"]
for k,r in enumerate(order):
    L.append(rf"\multicolumn{{6}}{{l}}{{\textbf{{Drone {k+1} (home {sc[r]}, {len(chains[r])} legs)}}}} \\")
    for i,j in enumerate(chains[r],1):
        f=F[j]; lab=(f"{f['o']}$\\to${f['d']} ferry" if f['kind']=='E' else f"{f['o']}$\\to${f['d']}")
        L.append(f" & {i} & {lab} & {f['p']} & {hm(f['dep'])} & {hm(f['arr'])} \\\\")
    L.append(r"\midrule")
L.append(r"\end{longtable}")
open(REPORTS / "tables_consol6.tex","w").write("\n".join(L))
print("\nsaved consolidated6.json, figs2/gantt6.pdf, tables_consol6.tex")
