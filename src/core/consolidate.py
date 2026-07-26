import json, math
from core import build_milp as B
from core.paths import RESULTS
INF=1e18
routes=[('A','B'),('B','C'),('C','B'),('B','A'),('A','C'),('C','A')]
# per-route hourly demand q[h_index 0..9]
q={r:[0]*10 for r in routes}
for h,lst in B.orders.items():
    for o,d,W in lst:
        q[(o,d)][h-8]=W
def tau(o,d,load): return B.flight_sec(o,d,load)

allbins={}; tload_prime=0.0
print("=== optimal same-route consolidation (DP), per route ===")
print(f"{'route':>6} {'kg':>4} {'my#fl':>6} {'cons#fl':>8}  bins(load@hours)")
for r in routes:
    o,d=r; Q=q[r]; n=len(Q)
    dp=[[INF]*11 for _ in range(n+1)]; bp=[[None]*11 for _ in range(n+1)]
    dp[0][0]=0.0
    for i in range(n):
        Qi=Q[i]
        for L in range(11):
            if dp[i][L]>=INF: continue
            xs=range(0,min(Qi,10-L)+1) if L>0 else [0]
            for x in xs:
                bem=[]; cadd=0.0
                if L>0:
                    bl=L+x; cadd=tau(o,d,bl); bem.append(dict(load=bl,hs=i-1,he=(i if x>0 else i-1)))
                rem=Qi-x
                ylo=max(0,rem-10); yhi=min(rem,10)
                for y in range(ylo,yhi+1):
                    cadd2=0.0; bem2=list(bem)
                    if y>0: cadd2=tau(o,d,y); bem2.append(dict(load=y,hs=i,he=i))
                    Lp=rem-y
                    nc=dp[i][L]+cadd+cadd2
                    if nc<dp[i+1][Lp]-1e-9:
                        dp[i+1][Lp]=nc; bp[i+1][Lp]=(L,bem2)
    # final
    bestL=min(range(11),key=lambda L:dp[n][L]+(tau(o,d,L) if L>0 else 0))
    bins=list(bp and [])  # reconstruct
    curL=bestL; collected=[]
    if curL>0: collected.append(dict(load=curL,hs=n-1,he=n-1))
    for i in range(n,0,-1):
        Lprev,bem=bp[i][curL]; collected=bem+collected; curL=Lprev
    assert curL==0
    allbins[r]=collected
    Tl=sum(tau(o,d,b['load']) for b in collected)/60.0; tload_prime+=Tl
    myfl=sum(math.ceil(W/10) for W in Q)
    print(f"{o}->{d} {sum(Q):>4} {myfl:>6} {len(collected):>8}  "+
          ", ".join(f"{b['load']}@{b['hs']+8}-{b['he']+8}" if b['hs']!=b['he'] else f"{b['load']}@{b['hs']+8}" for b in collected))
Fprime=sum(len(v) for v in allbins.values())
print(f"\nConsolidated: flights F'={Fprime}, T_load'={tload_prime:.2f} min  (vs no-consol 96 flights, 3960.72 min)")

# build consolidated shipment set S'
Sprime=[]
for r in routes:
    o,d=r
    for b in allbins[r]:
        rsec=b['he']*3600; esec=b['hs']*3600+7200; ld=b['load']
        Sprime.append(dict(o=o,d=d,p=ld,r=rsec,e=esec,tau=tau(o,d,ld)))
# bound check
for k in (5,6,7):
    swaps=max(0,Fprime-k); Tmin=tload_prime+swaps*B.TURNAROUND/60.0
    print(f"  k={k}: T_min={Tmin:.2f} vs cap {k*((11*3600+B.TURNAROUND)/60.0):.2f} -> {'bound EXCLUDES' if Tmin>k*((11*3600+B.TURNAROUND)/60.0)+1e-6 else 'bound allows'}")

# MILP with consolidated set
B.set_custom_S(Sprime); B.setup_grid(60)
res={}
pmin,stmin,objmin,dmin,*_=B.build(time_limit=400,objective='drones')
Nstar=int(round(objmin)) if stmin=='Optimal' else stmin
res['Nstar_consolidated']=Nstar; res['status']=stmin
print(f"\nMILP min drones WITH consolidation = {Nstar}  ({stmin}, {dmin:.1f}s)")
for k in (6,5):
    pk,stk,_,dk,*_=B.build(fix_total=k,time_limit=400)
    fk=(pk.status==1); res[f'feas_{k}']=fk
    print(f"  {k} drones feasible (consolidated)? {fk}  ({stk}, {dk:.1f}s)")
res['Fprime']=Fprime; res['Tload_prime']=round(tload_prime,2)
json.dump(res,open(RESULTS / "consolidate_study.json","w"),indent=1)
print("saved consolidate_study.json")
