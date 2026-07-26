import json, math
from core import build_milp as B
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
                    if x>0 and tau(o,d,bl) > 3600-mw:   # cross-hour bin window = 3600-tau must be >= mw
                        continue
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

def build_Sprime(mw):
    Sprime=[]; Fp=0; Tlp=0.0
    for (o,d) in routes:
        for b in pack(o,d,q[(o,d)],mw):
            Sprime.append(dict(o=o,d=d,p=b['load'],r=b['he']*3600,e=b['hs']*3600+7200,tau=tau(o,d,b['load'])))
            Fp+=1; Tlp+=tau(o,d,b['load'])/60.0
    return Sprime,Fp,Tlp

print(f"{'min_win(s)':>10} {'F' :>4} {'T_load':>8} {'bound6':>8} {'6 feas?':>8} {'N*':>4}")
out={}
for mw in [0,60,300,600,900,1500,2400,3600]:
    Sprime,Fp,Tlp=build_Sprime(mw)
    b6 = (Tlp+max(0,Fp-6)*0.25) <= 6*660.25+1e-6
    B.set_custom_S(Sprime); B.setup_grid(60)
    p6,st6,_,d6,*_=B.build(fix_total=6,time_limit=200)
    f6=(p6.status==1)
    Nstar=''
    if mw in (0,3600):
        pm,stm,objm,dm,*_=B.build(time_limit=200,objective='drones'); Nstar=int(round(objm)) if stm=='Optimal' else stm
    out[str(mw)]=dict(F=Fp,T_load=round(Tlp,2),bound_allows6=bool(b6),feas6=bool(f6),Nstar=Nstar)
    print(f"{mw:>10} {Fp:>4} {Tlp:>8.2f} {str(b6):>8} {str(f6):>8} {str(Nstar):>4}")
json.dump(out,open("sweep_consolidate.json","w"),indent=1)
print("saved sweep_consolidate.json")
