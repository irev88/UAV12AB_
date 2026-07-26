import json, math
from collections import defaultdict
from core import build_milp as B
INF=1e18; routes=[('A','B'),('B','C'),('C','B'),('B','A'),('A','C'),('C','A')]
q={r:[0]*10 for r in routes}
for h,lst in B.orders.items():
    for o,d,W in lst: q[(o,d)][h-8]=W
def tau(o,d,l): return B.flight_sec(o,d,l)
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
                    cadd=tau(o,d,bl); attr={i-1:L}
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
def hm(s): s=int(s); t=8*3600+s; return f"{t//3600:02d}:{(t%3600)//60:02d}:{t%60:02d}"
sched=json.load(open("consolidated6.json"))
leg_pool=defaultdict(list)
for dr in sched['drones']:
    for f in dr['flights']:
        if f['kind']=='L':
            leg_pool[((f['o'],f['d']),(f['deadline']-7200)//3600,f['release']//3600,f['p'])].append((f['dep'],f['arr']))
nbr={}; 
merged=full10=single=0
for r in routes:
    o,d=r; coll=pack_attr(o,d,q[r]); nbr[r]=coll
    for b in coll: b['_leg']=leg_pool[(r,b['hs'],b['he'],b['load'])].pop(0)
    for b in coll:
        if b['hs']!=b['he']: merged+=1
        else: single+=1
        if b['load']==10: full10+=1
print(f"TOTAL loaded flights = {sum(len(nbr[r]) for r in routes)}  (full-10kg={full10}, single-hour={single}, merged-two-hour={merged})\n")
for r in routes:
    o,d=r
    print(f"=== {o}->{d}  (Appendix-2 hourly weights: {[q[r][h] for h in range(10)]}) ===")
    print("   flights (dep-arr : load kg <- hours[kg]):")
    for b in nbr[r]:
        comp=" + ".join(f"h{h+8}[{kg}]" for h,kg in sorted(b['attr'].items()))
        hh=f"h{b['hs']+8}-h{b['he']+8}" if b['hs']!=b['he'] else f"h{b['hs']+8}"
        print(f"      {hm(b['_leg'][0])}-{hm(b['_leg'][1])} : {b['load']:>2} kg  <- {hh}  ({comp})")
    print("   per-order apportionment (order kg -> how it is carried):")
    for h in range(10):
        W=q[r][h]
        parts=[f"{b['attr'][h]}kg on flight {hm(b['_leg'][0])}-{hm(b['_leg'][1])}(load{b['load']},{('h%d-h%d'%(b['hs']+8,b['he']+8)) if b['hs']!=b['he'] else 'h%d'%(h+8)})" for b in nbr[r] if h in b['attr']]
        # classify vs even / full10+rem
        even = (len(parts)==2 and abs(b['attr'][h]-W/2)<1e-6 for b in [None])  # placeholder
        print(f"      {h+8:02d}:00  W={W:>2} -> " + "; ".join(parts))
    print()
