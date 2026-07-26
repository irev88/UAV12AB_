import math, time
from collections import defaultdict
import pulp

# ---------------- Data ----------------
fast={0:25.0,2:24.5,4:24.0,5:23.0,8:21.0,10:20.0}
testp=[0,2,4,5,8,10]
def vfast(p):
    if p in fast: return fast[p]
    for i in range(len(testp)-1):
        a,b=testp[i],testp[i+1]
        if a<=p<=b: return fast[a]+(fast[b]-fast[a])*(p-a)/(b-a)
def T_end(p,v):
    x=v-25.0
    return 4.0-0.2495*p-0.1912*x-0.003895*p*p+0.007485*p*x+0.008688*x*x
dist={('A','B'):20,('B','A'):20,('B','C'):15,('C','B'):15,('C','A'):8,('A','C'):8}
CENT=['A','B','C']
HORIZON=39630              # 19:00:30 in seconds after 08:00
TURNAROUND=30              # automated battery swap / turnaround (s)

def flight_sec(o,d,p):
    return math.ceil(dist[(o,d)]/vfast(p)*3600)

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
SPLIT='maxload'
def f_inv(p):                       # 1/v(p): total flight time of a 2-load order ~ d*(f(a)+f(W-a))
    return 1.0/vfast(p)
def loads_for(W,policy):
    if W<=10: return [W]
    if policy=='maxload': return [10,W-10]
    if policy=='even':    return [W/2.0,W/2.0]
    lo,hi=W-10.0,10.0
    if policy=='optint':
        a=min(range(int(lo),int(hi)+1),key=lambda x:f_inv(x)+f_inv(W-x)); return [float(a),float(W-a)]
    best_a,best_v=lo,f_inv(lo)+f_inv(hi); a=lo
    while a<=hi+1e-9:
        val=f_inv(a)+f_inv(W-a)
        if val<best_v-1e-12: best_v,best_a=val,a
        a+=0.01
    return [round(best_a,3),round(W-best_a,3)]
def build_S(policy):
    global S,SPLIT
    SPLIT=policy; S=[]
    for h,lst in orders.items():
        r=(h-8)*3600
        for o,d,W in lst:
            for L in loads_for(W,policy):
                S.append(dict(o=o,d=d,p=L,r=r,e=r+7200,tau=flight_sec(o,d,L)))
build_S('maxload')
def set_custom_S(shipments):
    """Replace the shipment set (used to test order-consolidation scenarios)."""
    global S
    S=[dict(s) for s in shipments]

def ready_slot(dep_slot,tau): return math.ceil((dep_slot*DT+tau+TURNAROUND)/DT)

def setup_grid(dt):
    """(Re)build the dispatch grid of width dt seconds and the arc sets."""
    global DT,NSLOT,feas,EMPTY
    DT=dt
    NSLOT=HORIZON//DT + 1
    feas={}
    for s,sh in enumerate(S):
        tmin=math.ceil(sh['r']/DT)
        tmax=(sh['e']-sh['tau'])//DT
        frac=(sh['tau']/3600)/T_end(sh['p'],vfast(sh['p']))
        assert frac<=0.80+1e-9
        feas[s]=list(range(tmin,tmax+1))
    EMPTY={}
    for (o,d),dkm in dist.items():
        tau0=math.ceil(dkm/25.0*3600)
        tmax=(HORIZON-tau0)//DT
        EMPTY[(o,d)]=(tau0,list(range(0,tmax+1)))
    return NSLOT

setup_grid(60)   # default grid; call setup_grid(dt) to refine
print("Shipments:",len(S)," NSLOT:",NSLOT," z:",sum(len(v) for v in feas.values())," y:",sum(len(v[1]) for v in EMPTY.values()))

# ---------------- Build PuLP model ----------------
def build(fixed_init=None, time_limit=600, objective='drones', DT=None, fix_total=None, fix_empty=None):
    if DT is not None:
        setup_grid(DT)
    prob=pulp.LpProblem("uav",pulp.LpMinimize)
    xinit={c:pulp.LpVariable(f"x_{c}",lowBound=0,cat="Integer") for c in CENT}
    if fixed_init:
        for c in CENT:
            prob+= xinit[c]==fixed_init[c]
    if fix_total is not None:
        prob+= pulp.lpSum(xinit[c] for c in CENT)==fix_total
    # inventory I[c][t], t=0..NSLOT
    I={(c,t):pulp.LpVariable(f"I_{c}_{t}",lowBound=0,cat="Continuous") for c in CENT for t in range(NSLOT+1)}
    z={}
    for s in range(len(S)):
        for t in feas[s]:
            z[(s,t)]=pulp.LpVariable(f"z_{s}_{t}",cat="Binary")
    y={}
    for (o,d),(tau0,ts) in EMPTY.items():
        for t in ts:
            y[(o,d,t)]=pulp.LpVariable(f"y_{o}{d}_{t}",lowBound=0,cat="Integer")
    # initial inventory
    for c in CENT:
        prob+= I[(c,0)]==xinit[c]
    # precompute inflow contributions: inflow[c][t] = list of var coeffs becoming ready at c at slot t
    inflow=defaultdict(list)   # (c,t) -> list of vars
    outflow=defaultdict(list)  # (c,t) -> list of vars departing from c at slot t
    for s in range(len(S)):
        sh=S[s]
        for t in feas[s]:
            outflow[(sh['o'],t)].append(z[(s,t)])
            rs=ready_slot(t,sh['tau'])
            if rs<=NSLOT:
                inflow[(sh['d'],rs)].append(z[(s,t)])
    for (o,d),(tau0,ts) in EMPTY.items():
        for t in ts:
            outflow[(o,t)].append(y[(o,d,t)])
            rs=ready_slot(t,tau0)
            if rs<=NSLOT:
                inflow[(d,rs)].append(y[(o,d,t)])
    # balance: I[c,t+1]-I[c,t]+outflow[c,t]-inflow[c,t+1]=0 for t=0..NSLOT-1
    for c in CENT:
        for t in range(NSLOT):
            expr=I[(c,t+1)]-I[(c,t)]
            for v in outflow.get((c,t),[]): expr+=v
            for v in inflow.get((c,t+1),[]): expr-=v
            prob+= expr==0
    # NO ANTICIPATORY DEPARTURE: departures at slot t cannot exceed drones present at start of slot t
    for c in CENT:
        for t in range(NSLOT):
            ov=outflow.get((c,t),[])
            if ov:
                prob+= I[(c,t)]>=pulp.lpSum(ov)
    # coverage
    for s in range(len(S)):
        prob+= pulp.lpSum(z[(s,t)] for t in feas[s])==1
    # Optional lexicographic-stage fixing of the empty-ferry count.
    if fix_empty is not None:
        prob += pulp.lpSum(y[k] for k in y) == fix_empty
    # objective
    if objective=='drones':
        prob+= pulp.lpSum(xinit[c] for c in CENT)
    elif objective=='empty':
        prob+= pulp.lpSum(y[k] for k in y)
    elif objective=='slack':
        # Exact max--min delivery-margin stage.  If z[s,t]=1, theta is at
        # most e_s-(t*DT+tau_s); otherwise the big-M term deactivates it.
        theta=pulp.LpVariable('min_deadline_slack', lowBound=0)
        M=HORIZON+7200
        for s in range(len(S)):
            sh=S[s]
            for t in feas[s]:
                prob += theta <= sh['e']-(t*DT+sh['tau']) + M*(1-z[(s,t)])
        prob += -theta
        prob._min_deadline_slack=theta
    else: # 'early': lexicographic -> min empty ferries, then min total departure time
        M=100000
        prob+= M*pulp.lpSum(y[k] for k in y) + pulp.lpSum(t*z[(s,t)] for s in range(len(S)) for t in feas[s])
    solver=pulp.PULP_CBC_CMD(msg=0,timeLimit=time_limit,threads=4)
    t0=time.time()
    prob.solve(solver)
    dt=time.time()-t0
    status=pulp.LpStatus[prob.status]
    obj=pulp.value(prob.objective) if prob.status==1 else None
    return prob,status,obj,dt,xinit,I,z,y

if __name__=="__main__":
    prob,status,obj,dt,xinit,I,z,y=build(time_limit=900)
    print("STATUS:",status," OBJ(min drones):",obj," time:",round(dt,1),"s")
    if prob.status==1:
        init={c:int(round(xinit[c].value())) for c in CENT}
        print("Initial split:",init)
        nempty=sum(1 for k,v in y.items() if v.value() and v.value()>0.5)
        print("Empty repositioning flights used:",nempty)
