import math,time,json
import pulp
from core import build_milp as B
# routes and per-hour orders
orders=B.orders
routes=[('A','B'),('B','C'),('C','B'),('B','A'),('A','C'),('C','A')]
# commodities = (o,d,h,W)
comm=[]
for h,lst in orders.items():
    for o,d,W in lst: comm.append((o,d,h,W))
# empty-speed leg slots for a given DT (ceil => valid grid schedule)
def leg_slots(DT):
    L={}
    for (o,d),dkm in B.dist.items():
        L[(o,d)]=math.ceil(dkm/25.0*3600/DT)
    return L
def slot(sec,DT): return sec//DT   # release/deadline on grid (release exact multiple; deadline exact)
def build_mc(DT, drone_cat='Integer', N=None, tlim=600):
    L=leg_slots(DT); HORIZON=39615; T=HORIZON//DT
    third={('A','B'):'C',('B','A'):'C',('B','C'):'A',('C','B'):'A',('A','C'):'B',('C','A'):'B'}
    prob=pulp.LpProblem("mc",pulp.LpMinimize)
    CENT=B.CENT
    x={c:pulp.LpVariable(f"x_{c}",lowBound=0,cat=drone_cat) for c in CENT}
    if N is not None: prob+=pulp.lpSum(x[c] for c in CENT)==N
    # drone flow
    dw={(c,t):pulp.LpVariable(f"dw_{c}_{t}",lowBound=0,cat=drone_cat) for c in CENT for t in range(T+1)}
    dm={}
    for (o,d) in routes:
        for t in range(T+1):
            if t+L[(o,d)]<=T: dm[(o,d,t)]=pulp.LpVariable(f"dm_{o}{d}_{t}",lowBound=0,cat=drone_cat)
    # drone conservation
    for c in CENT:
        prob+= dw[(c,0)]==x[c]
    for c in CENT:
        for t in range(T):
            out=dw[(c,t+1)]
            inn=dw[(c,t)]
            for (o,d) in routes:
                if o==c and (o,d,t) in dm: out=out  # handled below
            # build expr
            expr=dw[(c,t+1)]-dw[(c,t)]
            for (o,d) in routes:
                if o==c and (o,d,t) in dm: expr+=dm[(o,d,t)]
                if d==c:
                    tt=t-L[(o,d)]
                    if tt>=0 and (o,d,tt) in dm: expr-=dm[(o,d,tt)]
            prob+=expr==0
    # cargo flow per commodity
    cap=defaultdict_list=None
    from collections import defaultdict
    arcload=defaultdict(list)  # drone move arc -> list of cargo vars on it
    # we will add capacity after creating cargo vars
    cargo_cons=defaultdict(lambda: pulp.LpAffineExpression())  # (k,c,t) -> expr (in-out)
    K=len(comm)
    nvars=0
    for k,(o,d,h,W) in enumerate(comm):
        t0=slot((h-8)*3600,DT); tmaxd=slot((h-8)*3600+7200,DT)
        knode=third[(o,d)]
        # injection fixed at (o,t0)
        inj=pulp.LpVariable(f"inj_{k}",lowBound=W,upBound=W)
        cargo_cons[(k,o,t0)]+=inj
        # wait at o and knode
        for c in (o,knode):
            for t in range(t0,T+1):
                if t<T:
                    w=pulp.LpVariable(f"cw_{k}_{c}_{t}",lowBound=0); nvars+=1
                    cargo_cons[(k,c,t)]+= -w
                    cargo_cons[(k,c,t+1)]+= w
        # transport arcs: at o: (o->d),(o->knode); at knode: (knode->d)
        def add_trans(c,cd,t):
            if t+L[(c,cd)]>T: return None
            v=pulp.LpVariable(f"ct_{k}_{c}{cd}_{t}",lowBound=0); 
            cargo_cons[(k,c,t)]+= -v
            cargo_cons[(k,cd,t+L[(c,cd)])]+= v
            arcload[(c,cd,t)].append(v)
            return v
        for t in range(t0,T+1):
            add_trans(o,d,t); add_trans(o,knode,t)
        for t in range(t0,T+1):
            add_trans(knode,d,t)
        # delivery at d
        for t in range(t0,min(tmaxd,T)+1):
            dl=pulp.LpVariable(f"cd_{k}_{t}",lowBound=0)
            cargo_cons[(k,d,t)]+= -dl
        # conservation ==0 at all (c,t) touched
    for (k,c,t),expr in cargo_cons.items():
        prob+= expr==0
    # capacity coupling
    for (o,d,t),varslist in arcload.items():
        if (o,d,t) in dm:
            prob+= pulp.lpSum(varslist) <= 10*dm[(o,d,t)]
    # objective / feasibility
    if N is None:
        prob+=pulp.lpSum(x[c] for c in CENT)
    else:
        prob+=0
    nvars+=len(dw)+len(dm)+len(x)
    solver=pulp.PULP_CBC_CMD(msg=0,timeLimit=tlim,threads=4)
    t1=time.time(); prob.solve(solver); el=time.time()-t1
    st=pulp.LpStatus[prob.status]; obj=pulp.value(prob.objective) if prob.status==1 else None
    return st,obj,el,nvars,len(arcload)
from collections import defaultdict
if __name__=="__main__":
    import sys
    DT=int(sys.argv[1]); mode=sys.argv[2]; tlim=int(sys.argv[3])
    if mode=="lp":
        st,obj,el,nv,na=build_mc(DT,drone_cat='Continuous',N=None,tlim=tlim)
        print(f"DT={DT} LP-relax min-drones = {obj}  ({st}, {el:.1f}s, vars~{nv}, cap-arcs {na})")
        json.dump({"DT":DT,"mode":"lp","lp_min":obj,"status":st},open("mc_result.json","a"))
    else:
        Nn=int(mode)
        st,obj,el,nv,na=build_mc(DT,drone_cat='Integer',N=Nn,tlim=tlim)
        print(f"DT={DT} N={Nn} feasible? {st=='Optimal'}  ({st}, {el:.1f}s, vars~{nv})")
        with open("mc_result.json","a") as f: json.dump({"DT":DT,"N":Nn,"status":st,"feas":st=='Optimal'},f); f.write("\n")
