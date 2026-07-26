import math
import numpy as np

# ---------- Appendix 1 test data: (payload kg, speed km/h, endurance h) ----------
data = [
 (0,25.0,4.00),(2,24.5,3.56),(2,24.0,3.70),(2,23.5,3.67),(2,23.0,3.85),
 (4,24.0,3.12),(4,23.5,3.24),(4,23.0,3.30),(4,22.5,3.38),
 (5,23.0,2.98),(5,22.5,3.02),(5,22.0,3.31),(5,21.5,3.40),
 (8,21.0,2.36),(8,20.5,2.44),(8,20.0,2.64),(8,19.5,2.73),
 (10,20.0,1.97),(10,19.5,2.02),(10,19.0,2.15),(10,18.5,2.23),(10,18.0,2.34),
]
# fastest tested speed per tested payload
from collections import defaultdict
sp=defaultdict(list)
for p,v,t in data: sp[p].append(v)
fast={p:max(vs) for p,vs in sp.items()}
print("Fastest tested speed per tested payload:",dict(sorted(fast.items())))

testp=sorted(fast.keys())  # 0,2,4,5,8,10
def vfast(p):
    if p in fast: return fast[p]
    # linear interpolation between surrounding tested payloads
    for i in range(len(testp)-1):
        a,b=testp[i],testp[i+1]
        if a<=p<=b:
            return fast[a]+(fast[b]-fast[a])*(p-a)/(b-a)
    raise ValueError(p)
print("\nInterpolated fastest speed v(p):")
for p in range(0,11):
    print(f"  p={p:2d} kg -> v={vfast(p):.4f} km/h")

# ---------- Task-1 endurance model (from fable.pdf eq.(1)) ----------
def T_end(p,v):
    x=v-25.0
    return 4.0-0.2495*p-0.1912*x-0.003895*p*p+0.007485*p*x+0.008688*x*x
print("\nEndurance model check T(0,25)=",T_end(0,25)," (should be 4.00)")
# range check: 0.8*v*T at p=0 -> should be <=100
print("0.8*25*T(0,25) =",0.8*25*T_end(0,25)," km (max range spec 100)")

# ---------- Fit our own quadratic to Appendix-1 to sanity check coefficients ----------
A=[];b=[]
for p,v,t in data:
    x=v-25.0
    A.append([1,p,x,p*p,p*x,x*x])
    b.append(t)
A=np.array(A);b=np.array(b)
coef,_,_,_=np.linalg.lstsq(A,b,rcond=None)
print("\nLeast-squares fit T = c0 + c1*p + c2*x + c3*p^2 + c4*p*x + c5*x^2")
print("  coeffs:",np.round(coef,5))
pred=A@coef
print("  max abs residual (h):",np.max(np.abs(pred-b)))

# ---------- Flight time for a leg ----------
dist={('A','B'):20,('B','A'):20,('B','C'):15,('C','B'):15,('C','A'):8,('A','C'):8}
def flight_seconds(o,d,p):
    v=vfast(p)
    return math.ceil(dist[(o,d)]/v*3600)  # ceiled to whole seconds

# ---------- Appendix 2 orders ----------
orders = {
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
# split each order into ceil(W/10) shipments
shipments=[]
for h, lst in orders.items():
    for o,d,W in lst:
        nfull=W//10; rem=W%10
        loads=[10]*nfull + ([rem] if rem>0 else [])
        for L in loads:
            shipments.append((h,o,d,L))
print("\n=== SHIPMENT SUMMARY ===")
print("Number of shipments |S| =",len(shipments))
print("Total mass (kg) =",sum(s[3] for s in shipments))
# payload distribution
from collections import Counter
print("Payload distribution:",dict(sorted(Counter(s[3] for s in shipments).items())))

# total loaded flight time
tot_sec=0
worst=0;worstleg=None
for h,o,d,L in shipments:
    fs=flight_seconds(o,d,L)
    tot_sec+=fs
    # battery fraction: flight hours / endurance, using fastest speed
    v=vfast(L); frac=(fs/3600.0)/T_end(L,v)
    if frac>worst: worst=frac; worstleg=(o,d,L,fs)
print("\nTotal loaded flight seconds =",tot_sec)
print("Total loaded flight MINUTES =",tot_sec/60.0)
print("Worst battery fraction =",round(worst,4),"on leg",worstleg)

# ---------- 6-drone impossibility ----------
T_window_min=(11*3600+30)/60.0  # 08:00 -> 19:00:15
print("\n=== 6-DRONE IMPOSSIBILITY ===")
print("Operating window (min) 08:00->19:00:15 =",T_window_min)
print("6 drones capacity (min) =",6*T_window_min)
print("7 drones capacity (min) =",7*T_window_min)
print("Loaded flight (min) =",tot_sec/60.0)
nswap_min=96-6  # rigorous lower bound: at least |S|-k swaps with k drones
print(f"Min swaps (|S|-6={nswap_min}) *15s =",nswap_min*30/60.0,"min")
Tmin6=tot_sec/60.0 + nswap_min*30/60.0
print("Min required with 6 drones (loaded+swaps, zero reposition) =",round(Tmin6,2))
print("Deficit vs 6-drone capacity =",round(Tmin6-6*T_window_min,2),"min  -> INFEASIBLE")
print("Slack with 7 drones (min) =",round(7*T_window_min-(tot_sec/60.0+(96-7)*30/60.0),2))
