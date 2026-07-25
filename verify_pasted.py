"""
verify_pasted.py -- INDEPENDENT verification of the exact 6-drone schedule
printed by reproduce6.py, against Appendix 2 (the problem's order table).

This script does NOT use reproduce6.py / build_milp.py / the consolidation DP.
It hard-codes (i) the pasted legs and (ii) Appendix 2, then checks:
  [A] per-leg capacity <= 10 kg;
  [B] route continuity (next origin = prev destination), 15 s swap between legs,
      and first leg at the stated home; home counts (A3,B2,C1), sum 6;
  [C] flight-time consistency of arr-dep with the speed model that generated
      the schedule (Appendix-1 fastest speed); reported, not used to judge orders;
  [D] route mass balance: sum of leg loads on each route = sum of Appendix-2 mass;
  [E] a STAND-ALONE linear program (cargo = continuous kg on a transportation
      polytope, hence integer at vertices) that assigns Appendix-2 cargo to the
      legs so that each leg is filled to its load and each order (route,hour) is
      delivered EXACTLY once, on a leg whose [dep,arr] lies inside that order's
      [release, deadline].  Feasibility of this LP == "the schedule delivers
      Appendix 2 exactly, on time, within capacity" -- with no reliance on the
      model that produced the schedule.
  [F] robustness: using the *user's* linear speed model v=25.41-0.5027m, recompute
      each leg's true arrival and confirm it is still <= every order assigned to it.
"""
from __future__ import annotations
import re, math
from collections import defaultdict
import pulp

def sec(hms):
    h, m, s = map(int, hms.split(":"))
    return (h - 8) * 3600 + m * 60 + s

def clock(t):
    t = int(round(t)); T = 8*3600 + t
    return f"{T//3600:02d}:{(T%3600)//60:02d}:{T%60:02d}"

# ---- speed models ---------------------------------------------------------
_VF = {0: 25.0, 2: 24.5, 4: 24.0, 5: 23.0, 8: 21.0, 10: 20.0}; _TP = [0, 2, 4, 5, 8, 10]
def v_mine(p):
    if p in _VF: return _VF[p]
    for i in range(len(_TP)-1):
        a, b = _TP[i], _TP[i+1]
        if a <= p <= b: return _VF[a] + (_VF[b]-_VF[a])*(p-a)/(b-a)
def v_user(p):  # the user's linear Task-1 model
    return 25.41 - 0.5027*p
DIST = {("A","B"):20,("B","A"):20,("B","C"):15,("C","B"):15,("C","A"):8,("A","C"):8}
def ft(mine, o, d, p):
    v = v_mine(p) if mine else v_user(p)
    return math.ceil(DIST[(o, d)] / v * 3600)

# ---- the pasted schedule (exactly as printed) -----------------------------
HOMES = {1:"A", 2:"A", 3:"A", 4:"B", 5:"B", 6:"C"}
RAW = {
1: """08:00:00-09:00:00 A-B 10 [load] due 10:00:00
09:01:00-09:46:00 B-C 10 [load] due 10:00:00
10:00:00-10:45:00 C-B 10 [load] due 12:00:00
11:00:00-12:00:00 B-A 10 [load] due 13:00:00
12:01:00-12:25:00 A-C 10 [load] due 14:00:00
12:26:00-12:50:00 C-A 10 [load] due 13:00:00
12:51:00-13:51:00 A-B 10 [load] due 14:00:00
14:00:00-15:00:00 B-A 10 [load] due 16:00:00
15:01:00-15:56:24 A-B 7 [load] due 17:00:00
16:00:00-16:43:55 B-C 9 [load] due 17:00:00
16:45:00-17:21:00 C-B 0 [ferry]
17:22:00-17:59:30 B-C 4 [load] due 18:00:00
18:00:00-18:43:55 C-B 9 [load] due 19:00:00""",
2: """08:00:00-09:00:00 A-B 10 [load] due 10:00:00
09:01:00-09:54:44 B-A 6 [load] due 11:00:00
10:00:00-11:00:00 A-B 10 [load] due 12:00:00
11:01:00-11:46:00 B-C 10 [load] due 12:00:00
12:00:00-12:45:00 C-B 10 [load] due 14:00:00
12:46:00-13:46:00 B-A 10 [load] due 14:00:00
13:47:00-14:42:24 A-B 7 [load] due 15:00:00
14:43:00-15:35:11 B-A 5 [load] due 16:00:00
15:36:00-16:00:00 A-C 10 [load] due 16:00:00
16:01:00-16:25:00 C-A 10 [load] due 17:00:00
16:26:00-16:50:00 A-C 10 [load] due 17:00:00
16:51:00-17:36:00 C-B 10 [load] due 18:00:00
17:37:00-18:22:00 B-C 10 [load] due 19:00:00""",
3: """09:00:00-10:00:00 A-B 10 [load] due 11:00:00
10:01:00-10:46:00 B-C 10 [load] due 11:00:00
11:00:00-11:24:00 C-A 10 [load] due 13:00:00
11:25:00-12:23:33 A-B 9 [load] due 13:00:00
12:24:00-13:14:00 B-A 4 [load] due 14:00:00
13:15:00-13:35:00 A-C 4 [load] due 14:00:00
13:36:00-13:59:25 C-A 9 [load] due 14:00:00
14:00:00-15:00:00 A-B 10 [load] due 16:00:00
15:01:00-15:46:00 B-C 10 [load] due 16:00:00
15:47:00-16:32:00 C-B 10 [load] due 17:00:00
16:33:00-17:30:09 B-A 8 [load] due 18:00:00
17:31:00-17:55:00 A-C 10 [load] due 18:00:00
17:56:00-18:20:00 C-A 10 [load] due 19:00:00
18:21:00-18:45:00 A-C 10 [load] due 19:00:00""",
4: """08:00:00-08:57:09 B-A 8 [load] due 10:00:00
09:00:00-09:58:33 A-B 9 [load] due 11:00:00
10:00:00-11:00:00 B-A 10 [load] due 12:00:00
11:01:00-11:25:00 A-C 10 [load] due 12:00:00
11:26:00-12:11:00 C-B 10 [load] due 13:00:00
12:12:00-12:57:00 B-C 10 [load] due 13:00:00
13:00:00-13:37:30 C-B 4 [load] due 14:00:00
13:38:00-14:35:09 B-A 8 [load] due 15:00:00
15:00:00-16:00:00 A-B 10 [load] due 17:00:00
16:01:00-16:59:33 B-A 9 [load] due 17:00:00
17:00:00-18:00:00 A-B 10 [load] due 18:00:00
18:01:00-18:53:11 B-A 5 [load] due 19:00:00""",
5: """08:00:00-08:45:00 B-C 10 [load] due 10:00:00
09:00:00-09:20:00 C-A 4 [load] due 10:00:00
09:21:00-09:45:00 A-C 10 [load] due 10:00:00
10:00:00-10:20:00 C-A 4 [load] due 11:00:00
10:21:00-11:19:33 A-B 9 [load] due 12:00:00
11:20:00-12:12:11 B-A 5 [load] due 13:00:00
12:13:00-13:13:00 A-B 10 [load] due 14:00:00
13:14:00-13:59:00 B-C 10 [load] due 14:00:00
14:00:00-14:23:25 C-A 9 [load] due 15:00:00
14:24:00-15:17:44 A-B 6 [load] due 16:00:00
15:18:00-16:03:00 B-C 10 [load] due 17:00:00
16:04:00-16:49:00 C-B 10 [load] due 17:00:00
16:50:00-17:33:55 B-C 9 [load] due 18:00:00
17:35:00-17:59:00 C-A 10 [load] due 18:00:00
18:00:00-18:58:33 A-B 9 [load] due 19:00:00""",
6: """08:00:00-08:45:00 C-B 10 [load] due 10:00:00
09:00:00-09:45:00 B-C 10 [load] due 11:00:00
10:00:00-10:45:00 C-B 10 [load] due 11:00:00
10:46:00-11:38:11 B-A 5 [load] due 12:00:00
11:39:00-12:03:00 A-C 10 [load] due 13:00:00
12:04:00-12:49:00 C-B 10 [load] due 13:00:00
12:50:00-13:35:00 B-C 10 [load] due 14:00:00
13:36:00-14:21:00 C-B 10 [load] due 15:00:00
14:22:00-15:07:00 B-C 10 [load] due 16:00:00
15:08:00-15:53:00 C-B 10 [load] due 16:00:00
15:54:00-16:52:33 B-A 9 [load] due 17:00:00
16:53:00-17:46:44 A-B 6 [load] due 18:00:00
17:47:00-18:47:00 B-A 10 [load] due 19:00:00""",
}
PAT = re.compile(r"(\d\d:\d\d:\d\d)-(\d\d:\d\d:\d\d)\s+([ABC])-([ABC])\s+(\d+)\s+\[(load|ferry)\](?:\s+due\s+(\d\d:\d\d:\d\d))?")
legs = []   # each: dict(drone,home,o,d,load,kind,dep,arr,due)
for dno, txt in RAW.items():
    for line in txt.strip().splitlines():
        m = PAT.match(line.strip())
        assert m, f"parse fail: {line!r}"
        dep, arr, o, d, load, kind, due = m.groups()
        legs.append(dict(drone=dno, home=HOMES[dno], o=o, d=d, load=int(load),
                         kind=kind, dep=sec(dep), arr=sec(arr),
                         due=(sec(due) if due else None)))

# ---- Appendix 2 (the problem order table) ---------------------------------
APP2 = {
 8:[("A","B",20),("B","C",18),("C","A",2),("A","C",5),("C","B",10),("B","A",8)],
 9:[("A","B",19),("B","C",13),("C","A",3),("A","C",5),("C","B",8),("B","A",6)],
 10:[("A","B",19),("B","C",17),("C","A",3),("A","C",8),("C","B",12),("B","A",15)],
 11:[("A","B",9),("B","C",8),("C","A",11),("A","C",12),("C","B",14),("B","A",15)],
 12:[("A","B",20),("B","C",18),("C","A",15),("A","C",13),("C","B",17),("B","A",14)],
 13:[("A","B",7),("B","C",6),("C","A",9),("A","C",1),("C","B",13),("B","A",8)],
 14:[("A","B",16),("B","C",18),("C","A",3),("A","C",4),("C","B",6),("B","A",15)],
 15:[("A","B",17),("B","C",16),("C","A",7),("A","C",13),("C","B",17),("B","A",18)],
 16:[("A","B",16),("B","C",15),("C","A",11),("A","C",12),("C","B",17),("B","A",8)],
 17:[("A","B",9),("B","C",13),("C","A",12),("A","C",11),("C","B",9),("B","A",15)],
}
orders = []  # (route, hour, W, release, deadline)
for h, lst in APP2.items():
    for o, d, W in lst:
        orders.append(((o, d), h, W, (h-8)*3600, (h-8)*3600 + 7200))

problems = []

# ---- [A] capacity ---------------------------------------------------------
for L in legs:
    if L["load"] > 10:
        problems.append(f"[A] drone {L['drone']} load {L['load']}>10")

# ---- [B] continuity / swap / home ----------------------------------------
by_drone = defaultdict(list)
for L in legs:
    by_drone[L["drone"]].append(L)
home_count = defaultdict(int)
for dno, Ls in by_drone.items():
    home_count[Ls[0]["home"]] += 1
    if Ls[0]["o"] != Ls[0]["home"]:
        problems.append(f"[B] drone {dno} first leg origin {Ls[0]['o']} != home {Ls[0]['home']}")
    for i in range(1, len(Ls)):
        if Ls[i]["o"] != Ls[i-1]["d"]:
            problems.append(f"[B] drone {dno} leg {i} origin {Ls[i]['o']} != prev dest {Ls[i-1]['d']}")
        if Ls[i]["dep"] < Ls[i-1]["arr"] + 15 - 1e-6:
            problems.append(f"[B] drone {dno} leg {i} swap violated")
if dict(home_count) != {"A":3, "B":2, "C":1} or sum(home_count.values()) != 6:
    problems.append(f"[B] homes {dict(home_count)} != A3B2C1")

# ---- [C] flight-time consistency with the generator's speed model ---------
ft_bad = 0
for L in legs:
    p = L["load"] if L["kind"] == "load" else 0
    if abs((L["arr"] - L["dep"]) - ft(True, L["o"], L["d"], p)) > 1e-6:
        ft_bad += 1
        problems.append(f"[C] drone {L['drone']} {L['o']}->{L['d']} {p}kg arr-dep {L['arr']-L['dep']} != {ft(True,L['o'],L['d'],p)}")

# ---- [D] route mass balance ----------------------------------------------
load_mass = defaultdict(int)
for L in legs:
    if L["kind"] == "load":
        load_mass[(L["o"], L["d"])] += L["load"]
order_mass = defaultdict(int)
for r, h, W, rel, dl in orders:
    order_mass[r] += W
for r in set(list(load_mass) + list(order_mass)):
    if load_mass[r] != order_mass[r]:
        problems.append(f"[D] route {r} leg-mass {load_mass[r]} != order-mass {order_mass[r]}")

# ---- [E] stand-alone assignment LP ---------------------------------------
load_legs = [L for L in legs if L["kind"] == "load"]
prob = pulp.LpProblem("assign", pulp.LpMinimize)
x = {}
for li, L in enumerate(load_legs):
    for oi, (r, h, W, rel, dl) in enumerate(orders):
        if r == (L["o"], L["d"]) and rel <= L["dep"] + 1e-9 and L["arr"] <= dl + 1e-9:
            x[(li, oi)] = pulp.LpVariable(f"x_{li}_{oi}", lowBound=0)
prob += 0  # feasibility
leg_vars = defaultdict(list)
order_vars = defaultdict(list)
for (li, oi), v in x.items():
    leg_vars[li].append(v)
    order_vars[oi].append(v)
for li, L in enumerate(load_legs):
    prob += pulp.lpSum(leg_vars[li]) == L["load"]
for oi in range(len(orders)):
    prob += pulp.lpSum(order_vars[oi]) == orders[oi][2]
prob.solve(pulp.PULP_CBC_CMD(msg=0))
lp_ok = (pulp.LpStatus[prob.status] == "Optimal")
# recover assignment
assign = defaultdict(list)   # order -> list of (leg_index, kg)
leg_orders = defaultdict(list)  # leg -> list of (order_index, kg)
if lp_ok:
    for (li, oi), v in x.items():
        val = v.value() or 0
        if val > 1e-6:
            assign[oi].append((li, round(val)))
            leg_orders[li].append((oi, round(val)))
    # exactness: each order fully delivered once
    for oi, (r, h, W, rel, dl) in enumerate(orders):
        tot = sum(k for _, k in assign[oi])
        if tot != W:
            problems.append(f"[E] order {r} {h}:00 delivered {tot} != {W}")
else:
    problems.append("[E] assignment LP INFEASIBLE -> schedule does NOT cover Appendix 2")

# ---- [E2] stand-alone assignment using the USER model's TRUE arrivals -----
# (the [E] assignment is valid for the generator model; here we ask whether the
#  SAME fixed legs can carry Appendix 2 on time when each leg's true arrival is
#  dep + flight_time_at_user_speed, i.e. robustness to the Task-1 model.)
min_slack_user = 1e9; min_slack_mine = 1e9; e2_ok = False
if lp_ok:
    for li in leg_orders:
        for oi, kg in leg_orders[li]:
            min_slack_mine = min(min_slack_mine, orders[oi][4] - load_legs[li]["arr"])
    prob2 = pulp.LpProblem("assign_user", pulp.LpMinimize); x2 = {}
    for li, L in enumerate(load_legs):
        true_arr_user = L["dep"] + ft(False, L["o"], L["d"], L["load"])
        for oi, (r, h, W, rel, dl) in enumerate(orders):
            if r == (L["o"], L["d"]) and rel <= L["dep"] + 1e-9 and true_arr_user <= dl + 1e-9:
                x2[(li, oi)] = pulp.LpVariable(f"u_{li}_{oi}", lowBound=0)
    prob2 += 0
    lv2 = defaultdict(list); ov2 = defaultdict(list)
    for (li, oi), v in x2.items():
        lv2[li].append(v); ov2[oi].append(v)
    for li, L in enumerate(load_legs):
        prob2 += pulp.lpSum(lv2[li]) == L["load"]
    for oi in range(len(orders)):
        prob2 += pulp.lpSum(ov2[oi]) == orders[oi][2]
    prob2.solve(pulp.PULP_CBC_CMD(msg=0))
    e2_ok = (pulp.LpStatus[prob2.status] == "Optimal")
    if e2_ok:
        for (li, oi), v in x2.items():
            val = v.value() or 0
            if val > 1e-6:
                L = load_legs[li]
                min_slack_user = min(min_slack_user, orders[oi][4] - (L["dep"] + ft(False, L["o"], L["d"], L["load"])))
    else:
        problems.append("[E2] under the USER linear speed model no on-time cargo assignment "
                        "exists for these exact legs (a tight leg, delayed by a preceding ferry, "
                        "is ~28s too slow) -> re-optimise the MILP under that speed model to fix")

# ---- report ---------------------------------------------------------------
print("=== INDEPENDENT VERIFICATION OF THE PASTED 6-DRONE SCHEDULE ===")
print(f"parsed legs = {len(legs)}  (loaded {len(load_legs)} + ferry {len(legs)-len(load_legs)})")
print(f"Appendix-2 orders = {len(orders)}  total mass = {sum(W for *_,W,_,_ in orders)} kg")
print(f"[A] capacity <=10 kg            : {'PASS' if not any('[A]' in p for p in problems) else 'FAIL'}")
print(f"[B] continuity/swap/home (3,2,1): {'PASS' if not any('[B]' in p for p in problems) else 'FAIL'}")
print(f"[C] arr-dep == generator flight time : {'PASS' if ft_bad==0 else f'FAIL ({ft_bad})'}")
print(f"[D] per-route mass balance      : {'PASS' if not any('[D]' in p for p in problems) else 'FAIL'}")
print(f"[E] stand-alone assignment LP (covers Appendix 2 exactly, on time) : {'FEASIBLE' if lp_ok else 'INFEASIBLE'}")
print(f"[E2] stand-alone assignment under USER linear model (robustness)   : {'FEASIBLE' if e2_ok else 'INFEASIBLE'}")
print(f"     min deadline slack  generator-model = {min_slack_mine:.0f}s ;  USER-model = {min_slack_user if e2_ok else float('nan'):.0f}s")
print()
if problems:
    print("PROBLEMS:")
    for p in problems:
        print("  -", p)
else:
    print("No problems found.")
print()
gen_probs = [p for p in problems if not p.startswith("[E2]")]
print(">>> VERIFIED under generator (Appendix-1 fastest) speed model :", (not gen_probs) and lp_ok, "<<<")
print(">>> VERIFIED under USER linear speed model                    :", (not gen_probs) and lp_ok and e2_ok, "<<<")

# ---- a few illustrative order->legs lines (eyeball the merges) -----------
if lp_ok:
    print("\nSample order fulfilment (route hour W -> legs dep-arr@kg):")
    show = {( "A","C"): [8,9], ("B","C"): [8,9], ("C","A"): [11,12], ("A","B"): [8,13]}
    for oi, (r, h, W, rel, dl) in enumerate(orders):
        if r in show and h in show[r]:
            parts = [f"{clock(load_legs[li]['dep'])}-{clock(load_legs[li]['arr'])}@{kg}kg" for li, kg in assign[oi]]
            print(f"   {r[0]}->{r[1]} {h:02d}:00 W={W:>2} -> " + "; ".join(parts))
