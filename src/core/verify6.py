import json, math
from collections import Counter, defaultdict
from core import build_milp as B
from core.paths import SCHEDULES

# ---- (1) Appendix 2 (as in the problem's appendix image) ----
APP2 = {
 8:[('A','B',20),('B','C',18),('C','A',2),('A','C',5),('C','B',10),('B','A',8)],
 9:[('A','B',19),('B','C',13),('C','A',3),('A','C',5),('C','B',8),('B','A',6)],
 10:[('A','B',19),('B','C',17),('C','A',3),('A','C',8),('C','B',12),('B','A',15)],
 11:[('A','B',9),('B','C',8),('C','A',11),('A','C',12),('C','B',14),('B','A',15)],
 12:[('A','B',20),('B','C',18),('C','A',15),('A','C',13),('C','B',17),('B','A',14)],
 13:[('A','B',7),('B','C',6),('C','A',9),('A','C',1),('C','B',13),('B','A',8)],
 14:[('A','B',16),('B','C',18),('C','A',3),('A','C',4),('C','B',6),('B','A',15)],
 15:[('A','B',17),('B','C',16),('C','A',7),('A','C',13),('C','B',17),('B','A',18)],
 16:[('A','B',16),('B','C',15),('C','A',11),('A','C',12),('C','B',17),('B','A',8)],
 17:[('A','B',9),('B','C',13),('C','A',12),('A','C',11),('C','B',9),('B','A',15)],
}
chk1 = (APP2 == B.orders)
print("[1] order data == Appendix 2 (problem appendix):", chk1)

# ---- (2) re-run consolidation DP WITH per-hour attribution ----
INF=1e18
routes=[('A','B'),('B','C'),('C','B'),('B','A'),('A','C'),('C','A')]
q={r:[0]*10 for r in routes}
for h,lst in B.orders.items():
    for o,d,W in lst: q[(o,d)][h-8]=W
def tau(o,d,load): return B.flight_sec(o,d,load)
MW=900
def pack_attr(o,d,Q):
    n=len(Q); dp=[[INF]*11 for _ in range(n+1)]; bp=[[None]*11 for _ in range(n+1)]; dp[0][0]=0.0
    for i in range(n):
        Qi=Q[i]
        for L in range(11):
            if dp[i][L]>=INF: continue
            xs=range(0,min(Qi,10-L)+1) if L>0 else [0]
            for x in xs:
                bins=[]; cadd=0.0
                if L>0:
                    bl=L+x
                    if x>0 and tau(o,d,bl)>3600-MW: continue
                    cadd=tau(o,d,bl)
                    attr={i-1:L}
                    if x>0: attr[i]=x
                    bins.append(dict(load=bl,hs=i-1,he=(i if x>0 else i-1),attr=attr))
                rem=Qi-x
                for y in range(max(0,rem-10),min(rem,10)+1):
                    cadd2=tau(o,d,y) if y>0 else 0.0; b2=list(bins)
                    if y>0: b2.append(dict(load=y,hs=i,he=i,attr={i:y}))
                    Lp=rem-y; nc=dp[i][L]+cadd+cadd2
                    if nc<dp[i+1][Lp]-1e-9: dp[i+1][Lp]=nc; bp[i+1][Lp]=(L,b2)
    bestL=min(range(11),key=lambda L:dp[n][L]+(tau(o,d,L) if L>0 else 0))
    curL=bestL; coll=[dict(load=curL,hs=n-1,he=n-1,attr={n-1:curL})] if curL>0 else []
    for i in range(n,0,-1):
        Lp,b2=bp[i][curL]; coll=b2+coll; curL=Lp
    return coll

bins_by_route={}
attr_sum=defaultdict(lambda: defaultdict(float))   # route -> hour_index -> kg
dp_bins_ms=Counter()
for r in routes:
    o,d=r; coll=pack_attr(o,d,q[r]); bins_by_route[r]=coll
    for b in coll:
        for h,kg in b['attr'].items(): attr_sum[r][h]+=kg
        dp_bins_ms[(r,b['hs'],b['he'],b['load'])]+=1
# coverage check
chk2=True
print("\n[2] per-order coverage (DP bins partition each order's mass):")
for r in routes:
    o,d=r
    for h in range(10):
        W=q[r][h]; got=attr_sum[r][h]
        ok=abs(got-W)<1e-6
        chk2&=ok
        if not ok: print(f"   MISMATCH {o}->{d} {h+8}:00 order={W} covered={got}")
print("   coverage exact for all 60 orders:", chk2)

# ---- (3) read schedule, derive bins from legs, compare multiset ----
sched=json.load(open(SCHEDULES / "consolidated6.json"))
init=sched['init']
sched_bins_ms=Counter()
legs_by_drone={}
problems=[]
def hm2(sec): sec=int(round(sec)); t=8*3600+sec; return f"{t//3600:02d}:{(t%3600)//60:02d}:{t%60:02d}"
home_count=Counter()
for dr in sched['drones']:
    did=dr['drone']; home=dr['start']; home_count[home]+=1
    legs=dr['flights']; legs_by_drone[did]=legs
    # first leg origin == home
    if legs[0]['o']!=home: problems.append(f"drone {did} first leg origin {legs[0]['o']} != home {home}")
    for idx,f in enumerate(legs):
        o,d,p=f['o'],f['d'],f['p']; dep,ar=f['dep'],f['arr']; kind=f['kind']
        # capacity
        if p>10+1e-9: problems.append(f"drone {did} leg {idx} load {p}>10")
        if kind=='L':
            rel=f['release']; dln=f['deadline']
            hs=(dln-7200)//3600; he=rel//3600
            # window covers hours hs,he ; dep>=release(=he*3600) ensures both available
            if dep < he*3600 - 1e-6: problems.append(f"drone {did} leg {idx} dep {hm2(dep)} before release {hm2(he*3600)}")
            if ar > hs*3600+7200 + 1e-6: problems.append(f"drone {did} leg {idx} arr {hm2(ar)} after deadline {hm2(hs*3600+7200)}")
            # also explicit per-hour: dep>=hs*3600 and dep>=he*3600 ; ar<=hs*3600+7200 and ar<=he*3600+7200
            for hh in (hs,he):
                if dep < hh*3600 - 1e-6: problems.append(f"drone {did} leg {idx} dep before release of hour {hh+8}")
                if ar > hh*3600+7200 + 1e-6: problems.append(f"drone {did} leg {idx} arr after deadline of hour {hh+8}")
            # flight time correct at fastest speed
            if abs((ar-dep) - tau(o,d,p)) > 1e-6: problems.append(f"drone {did} leg {idx} flight time {ar-dep} != tau {tau(o,d,p)}")
            # battery
            v=B.vfast(p); frac=(tau(o,d,p)/3600)/B.T_end(p,v)
            if frac>0.80+1e-9: problems.append(f"drone {did} leg {idx} battery {frac:.3f}>0.8")
            sched_bins_ms[((o,d),hs,he,p)]+=1
        else:  # ferry: empty, no cargo; just check empty flight time
            if abs((ar-dep)-tau(o,d,0))>1e-6: problems.append(f"drone {did} ferry leg {idx} time mismatch")
        # continuity with previous leg
        if idx>0:
            pf=legs[idx-1]
            if o!=pf['d']: problems.append(f"drone {did} leg {idx} origin {o} != prev dest {pf['d']}")
            if dep < pf['arr']+30 - 1e-6: problems.append(f"drone {did} leg {idx} dep {hm2(dep)} < prev arr+30s {hm2(pf['arr']+30)}")
chk3 = (sched_bins_ms == dp_bins_ms)
print("\n[3] schedule's delivered bins == DP bins (exact multiset):", chk3)
if not chk3:
    print("   only in DP:", (dp_bins_ms-sched_bins_ms))
    print("   only in schedule:", (sched_bins_ms-dp_bins_ms))

# ---- (4) home / init ----
chk4 = (dict(home_count)==init and sum(init.values())==6)
print("\n[4] home centres == init", init, "sum 6:", chk4, " homes:", dict(home_count))

# ---- per-order evidence table (cross-check vs Appendix 2) ----
# map each DP bin to a schedule leg (dep,arr) by signature
leg_pool=defaultdict(list)
for dr in sched['drones']:
    for f in dr['flights']:
        if f['kind']=='L':
            hs=(f['deadline']-7200)//3600; he=f['release']//3600
            leg_pool[((f['o'],f['d']),hs,he,f['p'])].append((f['dep'],f['arr']))
# assign each DP bin its schedule leg exactly once (a 2-hour bin shows in two hours)
for r in routes:
    for b in bins_by_route[r]:
        b['_leg']=leg_pool[(r,b['hs'],b['he'],b['load'])].pop(0)
print("\n[5] per-order cross-check (route hour : Appendix2 kg  ->  covering consolidated legs [dep-arr, load](hours))")
allok=True
for r in routes:
    o,d=r
    for h in range(10):
        W=q[r][h]
        # bins from this route whose attr includes hour h
        parts=[]
        for b in bins_by_route[r]:
            if h in b['attr']:
                da=b['_leg']
                parts.append(f"{hm2(da[0])}-{hm2(da[1])}@{b['load']}kg(h{b['hs']+8}-{b['he']+8})")
        tot=sum(b['attr'][h] for b in bins_by_route[r] if h in b['attr'])
        ok=abs(tot-W)<1e-6; allok&=ok
        print(f"   {o}->{d} {h+8:02d}:00  A2={W:>2}  sum={tot:>2} {'OK' if ok else 'FAIL'}  via {parts}")

print("\n============== SUMMARY ==============")
print("[1] orders==Appendix2     :", chk1)
print("[2] DP partitions orders  :", chk2)
print("[3] schedule==DP bins     :", chk3)
print("[4] homes/init sum=6      :", chk4)
print("[5] per-order legs match  :", allok)
print("continuity/cap/time/batt violations:", len(problems))
for p in problems[:30]: print("   -",p)
ALL = chk1 and chk2 and chk3 and chk4 and allok and len(problems)==0
print("\n>>> 6-DRONE CONSOLIDATED SCHEDULE VERIFIED:", ALL, "<<<")
