"""
reproduce6.py  --  self-contained reproduction of the 6-drone consolidated
optimum for HSMMC 2026 Task 2 Part 1 (same-route / cross-hour consolidation).

This bundles the logic spread across build_milp.py + extract6.py + verify6.py
into one runnable file.  Assumptions used here (the reference / report set):
  * max payload 10 kg; cargo divisible into integer kg;
  * same-route consolidation: cargo from two CONSECUTIVE hours on the same
    route may share one direct flight if (i) combined <= 10 kg, (ii) the flight
    departs after the later release, (iii) it arrives before the earlier
    deadline, i.e. the merged flight's dispatch window = 3600 - flight_time is
    at least W_MIN seconds (we use W_MIN = 900, the value that makes 6 feasible);
  * battery swap 30 s between trips; 20% reserve (fraction <= 0.80);
  * speed = fastest *tested* speed in Appendix 1 (piecewise-linear interp.);
  * endurance = the reference Task-1 quadratic, T(0,25)=4.00 exact;
  * dispatch grid 60 s; loading/take-off/landing times ignored.

What it prints:
  * min drones WITH consolidation  (= 6);
  * initial deployment (A,B,C);
  * the per-drone 6-drone schedule (loaded legs + ferries);
  * an independent self-check: orders == the appendix table, every order
    delivered exactly once within its window, and per-leg capacity / continuity
    / swap / flight-time / battery all satisfied.

Run:  pip install pulp  &&  python3 reproduce6.py     (a few seconds)
"""
from __future__ import annotations
import math, time, sys
from collections import defaultdict, deque, Counter
import pulp

# ----------------------------------------------------------------------------
# Data
# ----------------------------------------------------------------------------
CENT = ("A", "B", "C")
DIST = {("A", "B"): 20, ("B", "A"): 20, ("B", "C"): 15, ("C", "B"): 15,
        ("C", "A"): 8,  ("A", "C"): 8}
ROUTES = [("A", "B"), ("B", "C"), ("C", "B"), ("B", "A"), ("A", "C"), ("C", "A")]
ROUTES_SET = set(ROUTES)
THIRD = {("A", "B"): "C", ("B", "A"): "C", ("B", "C"): "A",
         ("C", "B"): "A", ("A", "C"): "B", ("C", "A"): "B"}
# Appendix 2 (the problem's order table)
ORDERS = {
    8:  [("A", "B", 20), ("B", "C", 18), ("C", "A", 2),  ("A", "C", 5),  ("C", "B", 10), ("B", "A", 8)],
    9:  [("A", "B", 19), ("B", "C", 13), ("C", "A", 3),  ("A", "C", 5),  ("C", "B", 8),  ("B", "A", 6)],
    10: [("A", "B", 19), ("B", "C", 17), ("C", "A", 3),  ("A", "C", 8),  ("C", "B", 12), ("B", "A", 15)],
    11: [("A", "B", 9),  ("B", "C", 8),  ("C", "A", 11), ("A", "C", 12), ("C", "B", 14), ("B", "A", 15)],
    12: [("A", "B", 20), ("B", "C", 18), ("C", "A", 15), ("A", "C", 13), ("C", "B", 17), ("B", "A", 14)],
    13: [("A", "B", 7),  ("B", "C", 6),  ("C", "A", 9),  ("A", "C", 1),  ("C", "B", 13), ("B", "A", 8)],
    14: [("A", "B", 16), ("B", "C", 18), ("C", "A", 3),  ("A", "C", 4),  ("C", "B", 6),  ("B", "A", 15)],
    15: [("A", "B", 17), ("B", "C", 16), ("C", "A", 7),  ("A", "C", 13), ("C", "B", 17), ("B", "A", 18)],
    16: [("A", "B", 16), ("B", "C", 15), ("C", "A", 11), ("A", "C", 12), ("C", "B", 17), ("B", "A", 8)],
    17: [("A", "B", 9),  ("B", "C", 13), ("C", "A", 12), ("A", "C", 11), ("C", "B", 9),  ("B", "A", 15)],
}
DT = 60                 # dispatch grid (s)
HORIZON = 39615         # 19:00:15 after 08:00 (s)
SWAP = 30               # battery swap (s)
W_MIN = 900             # min dispatch window for a merged flight (s)

# ----------------------------------------------------------------------------
# Task-1 models (reference set)
# ----------------------------------------------------------------------------
_VFAST = {0: 25.0, 2: 24.5, 4: 24.0, 5: 23.0, 8: 21.0, 10: 20.0}
_TP = [0, 2, 4, 5, 8, 10]
def vfast(p):
    if p in _VFAST:
        return _VFAST[p]
    for i in range(len(_TP) - 1):
        a, b = _TP[i], _TP[i + 1]
        if a <= p <= b:
            return _VFAST[a] + (_VFAST[b] - _VFAST[a]) * (p - a) / (b - a)
def endurance(p, v):
    x = v - 25.0
    return 4.0 - 0.2495*p - 0.1912*x - 0.003895*p*p + 0.007485*p*x + 0.008688*x*x

# ---- selectable Task-1 model: 'mine' (report/Appendix-1) or 'user' (linear) -
MODEL = sys.argv[1] if len(sys.argv) > 1 else "mine"
assert MODEL in ("mine", "user"), "usage: python3 reproduce6.py [mine|user]"
def v_user(p):
    return 25.41 - 0.5027*p
def end_user(p, v):
    return 8.832 - 0.3071*p - 0.1884*v
vsel = vfast if MODEL == "mine" else v_user
endsel = endurance if MODEL == "mine" else end_user
RESERVE = 0.20 if MODEL == "mine" else 0.0   # battery reserve (mine 20%, user 0%)

def flight_sec(o, d, load):
    return math.ceil(DIST[(o, d)] / vsel(load) * 3600)

# ----------------------------------------------------------------------------
# Consolidation: per-route DP that packs hourly cargo into <=10 kg direct
# flights minimising total flight time, merging consecutive hours only when the
# merged flight's window (3600 - flight_time) >= W_MIN.  Returns bins with the
# per-hour kg attribution (used for the self-check).
# ----------------------------------------------------------------------------
INF = 1e18
def pack(o, d, Q):
    n = len(Q)
    dp = [[INF]*11 for _ in range(n + 1)]
    bp = [[None]*11 for _ in range(n + 1)]
    dp[0][0] = 0.0
    for i in range(n):
        Qi = Q[i]
        for L in range(11):
            if dp[i][L] >= INF:
                continue
            xs = range(0, min(Qi, 10 - L) + 1) if L > 0 else [0]
            for x in xs:
                bins, cadd = [], 0.0
                if L > 0:
                    bl = L + x
                    if x > 0 and flight_sec(o, d, bl) > 3600 - W_MIN:
                        continue
                    cadd = flight_sec(o, d, bl)
                    attr = {i - 1: L}
                    if x > 0:
                        attr[i] = x
                    bins.append(dict(load=bl, hs=i - 1, he=(i if x > 0 else i - 1), attr=attr))
                rem = Qi - x
                for y in range(max(0, rem - 10), min(rem, 10) + 1):
                    cadd2 = flight_sec(o, d, y) if y > 0 else 0.0
                    b2 = list(bins)
                    if y > 0:
                        b2.append(dict(load=y, hs=i, he=i, attr={i: y}))
                    Lp = rem - y
                    nc = dp[i][L] + cadd + cadd2
                    if nc < dp[i + 1][Lp] - 1e-9:
                        dp[i + 1][Lp] = nc
                        bp[i + 1][Lp] = (L, b2)
    bestL = min(range(11), key=lambda L: dp[n][L] + (flight_sec(o, d, L) if L > 0 else 0))
    curL = bestL
    coll = [dict(load=curL, hs=n - 1, he=n - 1, attr={n - 1: curL})] if curL > 0 else []
    for i in range(n, 0, -1):
        Lp, b2 = bp[i][curL]
        coll = b2 + coll
        curL = Lp
    return coll

# ----------------------------------------------------------------------------
# Network-flow MILP over the consolidated bins (with the explicit
# no-anticipatory-departure constraint).
# ----------------------------------------------------------------------------
def ready_slot(dep_slot, tau):
    return math.ceil((dep_slot*DT + tau + SWAP) / DT)

def build_and_solve(bins_by_route, fix_total=None, objective="drones", tlim=300):
    # build shipment list S from bins
    S = []
    for (o, d) in ROUTES:
        for b in bins_by_route[(o, d)]:
            S.append(dict(o=o, d=d, p=b["load"], r=b["he"]*3600,
                          e=b["hs"]*3600 + 7200, tau=flight_sec(o, d, b["load"])))
    NSLOT = HORIZON // DT
    feas = {}
    for s, sh in enumerate(S):
        tmin = math.ceil(sh["r"] / DT)
        tmax = (sh["e"] - sh["tau"]) // DT
        assert (sh["tau"]/3600) / endsel(sh["p"], vsel(sh["p"])) <= (1.0 - RESERVE) + 1e-9
        feas[s] = list(range(tmin, tmax + 1))
    EMPTY = {}
    for (o, d), dkm in DIST.items():
        tau0 = math.ceil(dkm / 25.0 * 3600)
        EMPTY[(o, d)] = (tau0, list(range(0, (HORIZON - tau0) // DT + 1)))

    prob = pulp.LpProblem("uav6", pulp.LpMinimize)
    xinit = {c: pulp.LpVariable(f"x_{c}", lowBound=0, cat="Integer") for c in CENT}
    if fix_total is not None:
        prob += pulp.lpSum(xinit[c] for c in CENT) == fix_total
    I = {(c, t): pulp.LpVariable(f"I_{c}_{t}", lowBound=0) for c in CENT for t in range(NSLOT + 1)}
    z = {(s, t): pulp.LpVariable(f"z_{s}_{t}", cat="Binary") for s in range(len(S)) for t in feas[s]}
    y = {(o, d, t): pulp.LpVariable(f"y_{o}{d}_{t}", lowBound=0, cat="Integer")
         for (o, d), (_, ts) in EMPTY.items() for t in ts}
    for c in CENT:
        prob += I[(c, 0)] == xinit[c]
    outflow, inflow = defaultdict(list), defaultdict(list)
    for s, sh in enumerate(S):
        for t in feas[s]:
            outflow[(sh["o"], t)].append(z[(s, t)])
            rs = ready_slot(t, sh["tau"])
            if rs <= NSLOT:
                inflow[(sh["d"], rs)].append(z[(s, t)])
    for (o, d), (tau0, ts) in EMPTY.items():
        for t in ts:
            outflow[(o, t)].append(y[(o, d, t)])
            rs = ready_slot(t, tau0)
            if rs <= NSLOT:
                inflow[(d, rs)].append(y[(o, d, t)])
    for c in CENT:
        for t in range(NSLOT):
            expr = I[(c, t + 1)] - I[(c, t)]
            expr += pulp.lpSum(outflow.get((c, t), []))
            expr -= pulp.lpSum(inflow.get((c, t + 1), []))
            prob += expr == 0
            if outflow.get((c, t)):                      # no-anticipatory departure
                prob += I[(c, t)] >= pulp.lpSum(outflow[(c, t)])
    for s in range(len(S)):
        prob += pulp.lpSum(z[(s, t)] for t in feas[s]) == 1
    if objective == "drones":
        prob += pulp.lpSum(xinit[c] for c in CENT)
    else:  # 'early': min ferries, then earliest departures
        prob += 100000*pulp.lpSum(y[k] for k in y) + pulp.lpSum(t*z[(s, t)] for s in range(len(S)) for t in feas[s])
    t0 = time.time()
    prob.solve(pulp.PULP_CBC_CMD(msg=0, timeLimit=tlim, threads=4))
    return pulp.LpStatus[prob.status], (time.time() - t0), xinit, z, y, S, feas

# ----------------------------------------------------------------------------
# Chain the chosen flights into drone routes (bipartite matching).
# ----------------------------------------------------------------------------
def chain(init, flights):
    tokens = [(c, 0, "INIT", None) for c in CENT for _ in range(init[c])]
    for i, f in enumerate(flights):
        tokens.append((f["d"], f["ready"], "ARR", i))
    nL, nR = len(tokens), len(flights)
    byo = defaultdict(list)
    for j, f in enumerate(flights):
        byo[f["o"]].append(j)
    adj = [[] for _ in range(nL)]
    for ti, (c, rt, k, fi) in enumerate(tokens):
        for j in byo[c]:
            if rt <= flights[j]["dep"]:
                adj[ti].append(j)
    pairU, pairV, dist = [-1]*nL, [-1]*nR, [0]*nL
    def bfs():
        dq = deque(); found = False
        for u in range(nL):
            if pairU[u] == -1:
                dist[u] = 0; dq.append(u)
            else:
                dist[u] = INF
        while dq:
            u = dq.popleft()
            for v in adj[u]:
                pu = pairV[v]
                if pu == -1:
                    found = True
                elif dist[pu] == INF:
                    dist[pu] = dist[u] + 1; dq.append(pu)
        return found
    import sys; sys.setrecursionlimit(200000)
    def dfs(u):
        for v in adj[u]:
            pu = pairV[v]
            if pu == -1 or (dist[pu] == dist[u] + 1 and dfs(pu)):
                pairU[u] = v; pairV[v] = u; return True
        dist[u] = INF; return False
    mt = 0
    while bfs():
        for u in range(nL):
            if pairU[u] == -1 and dfs(u):
                mt += 1
    assert mt == nR, "chaining failed"
    pred = [None]*nR
    for u in range(nL):
        if pairU[u] != -1:
            v = pairU[u]
            pred[v] = "INIT" if tokens[u][2] == "INIT" else tokens[u][3]
    ich, ci = {}, 0
    for u in range(nL):
        if tokens[u][2] == "INIT":
            ich[u] = ci; ci += 1
    def root(j):
        cur = j; seen = set()
        while pred[cur] != "INIT":
            assert cur not in seen; seen.add(cur); cur = pred[cur]
        for u in range(nL):
            if tokens[u][2] == "INIT" and pairU[u] == cur:
                return ich[u], tokens[u][0]
    chains, sc = defaultdict(list), {}
    for j in range(nR):
        r, s = root(j); chains[r].append(j); sc[r] = s
    for r in chains:
        chains[r].sort(key=lambda j: flights[j]["dep"])
    return chains, sc

def hm(s):
    s = int(round(s)); t = 8*3600 + s
    return f"{t//3600:02d}:{(t%3600)//60:02d}:{t%60:02d}"

# ----------------------------------------------------------------------------
# Main
# ----------------------------------------------------------------------------
def main():
    # per-route hourly demand vector
    Q = {r: [0]*10 for r in ROUTES}
    for h, lst in ORDERS.items():
        for o, d, W in lst:
            Q[(o, d)][h - 8] = W
    bins_by_route = {r: pack(r[0], r[1], Q[r]) for r in ROUTES}

    # --- stage 1: minimum drones WITH consolidation ---
    stN, tN, xinitN, *_ = build_and_solve(bins_by_route, fix_total=None, objective="drones")
    N = int(round(sum(xinitN[c].value() for c in CENT))) if stN == "Optimal" else None
    print(f"[model = {MODEL}]  v(10) = {vsel(10):.3f} km/h, battery reserve = {RESERVE*100:.0f}%")
    print(f"[stage 1] min drones WITH consolidation = {N}  ({stN}, {tN:.1f}s)")

    # --- stage 2: fix fleet = N, earliest-departure, extract schedule ---
    st2, t2, xinit, z, y, S, feas = build_and_solve(bins_by_route, fix_total=N, objective="early")
    init = {c: int(round(xinit[c].value())) for c in CENT}
    flights = [dict(kind="L", o=sh["o"], d=sh["d"], p=sh["p"], dep=t*DT,
                    arr=t*DT + sh["tau"], ready=t*DT + sh["tau"] + SWAP,
                    deadline=sh["e"], release=sh["r"])
               for s, sh in enumerate(S) for t in feas[s]
               if z[(s, t)].value() and z[(s, t)].value() > 0.5]
    for (o, d), dkm in DIST.items():
        tau0 = math.ceil(dkm / 25.0 * 3600)
        for t in range(0, (HORIZON - tau0) // DT + 1):
            if y[(o, d, t)].value() and y[(o, d, t)].value() > 0.5:
                flights.append(dict(kind="E", o=o, d=d, p=0, dep=t*DT,
                                    arr=t*DT + tau0, ready=t*DT + tau0 + SWAP,
                                    deadline=None, release=None))
    chains, sc = chain(init, flights)
    print(f"[stage 2] fixed fleet = {N}, init (A,B,C) = {tuple(init[c] for c in CENT)}  ({st2}, {t2:.1f}s)")

    # --- print per-drone schedule ---
    print(f"\n=== {N}-DRONE CONSOLIDATED SCHEDULE (W_MIN={W_MIN}s) ===")
    for k in sorted(chains):
        print(f"\nDrone {k+1} (home {sc[k]}, {len(chains[k])} legs)")
        for j in chains[k]:
            f = flights[j]
            tag = "ferry" if f["kind"] == "E" else "load"
            due = "" if f["kind"] == "E" else f" due {hm(f['deadline'])}"
            print(f"   {hm(f['dep'])}->{hm(f['arr'])} {f['o']}->{f['d']} {f['p']:>2}kg [{tag}]{due}")

    # --- independent self-check ---
    probs = []
    # coverage: per (route,hour) sum of attribution == order weight
    attr_sum = defaultdict(lambda: defaultdict(float))
    for r in ROUTES:
        for b in bins_by_route[r]:
            for h, kg in b["attr"].items():
                attr_sum[r][h] += kg
    for r in ROUTES:
        for h in range(10):
            if abs(attr_sum[r][h] - Q[r][h]) > 1e-6:
                probs.append(f"coverage {r} h{h+8}: {attr_sum[r][h]} != {Q[r][h]}")
    # multiset of delivered bins == DP bins
    dp_ms = Counter((r, b["hs"], b["he"], b["load"]) for r in ROUTES for b in bins_by_route[r])
    sch_ms = Counter(((f["o"], f["d"]), (f["deadline"]-7200)//3600, f["release"]//3600, f["p"])
                     for f in flights if f["kind"] == "L")
    if dp_ms != sch_ms:
        probs.append("delivered bins != DP bins")
    # per-leg physical checks + continuity
    homec = Counter()
    for k in sorted(chains):
        homec[sc[k]] += 1
        for idx, j in enumerate(chains[k]):
            f = flights[j]
            if f["p"] > 10 + 1e-9:
                probs.append(f"drone {k+1} leg {idx} load>10")
            if f["kind"] == "L":
                he = f["release"]//3600; hs = (f["deadline"]-7200)//3600
                for hh in (hs, he):
                    if f["dep"] < hh*3600 - 1e-6:
                        probs.append(f"drone {k+1} leg {idx} dep before release h{hh+8}")
                    if f["arr"] > hh*3600 + 7200 + 1e-6:
                        probs.append(f"drone {k+1} leg {idx} arr after deadline h{hh+8}")
                if abs((f["arr"]-f["dep"]) - flight_sec(f["o"], f["d"], f["p"])) > 1e-6:
                    probs.append(f"drone {k+1} leg {idx} flight-time mismatch")
                frac = (flight_sec(f["o"], f["d"], f["p"])/3600)/endsel(f["p"], vsel(f["p"]))
                if frac > (1.0 - RESERVE) + 1e-9:
                    probs.append(f"drone {k+1} leg {idx} battery {frac:.3f}")
            if idx > 0:
                pf = flights[chains[k][idx-1]]
                if f["o"] != pf["d"]:
                    probs.append(f"drone {k+1} leg {idx} route discontinuity")
                if f["dep"] < pf["arr"] + SWAP - 1e-6:
                    probs.append(f"drone {k+1} leg {idx} swap violated")
            else:
                if f["o"] != sc[k]:
                    probs.append(f"drone {k+1} first leg not at home")
    if any(homec.get(c, 0) != init[c] for c in CENT):
        probs.append(f"homes {dict(homec)} != init {init}")
    nL = sum(1 for f in flights if f["kind"] == "L")
    nE = sum(1 for f in flights if f["kind"] == "E")
    viol = [f for f in flights if f["kind"] == "L" and f["arr"] > f["deadline"] + 1e-6]
    print("\n=== SELF-CHECK ===")
    print(f"loaded legs={nL}  ferries={nE}  deadline violations={len(viol)}  constraint violations={len(probs)}")
    for p in probs[:20]:
        print("   -", p)
    print("VERIFIED:", (not probs) and len(viol) == 0 and N == 6)

    # independent cross-check: a stand-alone cargo-assignment LP (a different
    # formulation from the MILP) confirming the load legs can carry ORDERS
    # exactly, each within its window at the SELECTED model's true arrivals.
    _ords = []
    for h, lst in ORDERS.items():
        for o, d, W in lst:
            _ords.append(((o, d), (h - 8)*3600, (h - 8)*3600 + 7200, W))
    _ll = [f for f in flights if f["kind"] == "L"]
    _p = pulp.LpProblem("xcheck", pulp.LpMinimize); _x = {}
    for li, L in enumerate(_ll):
        for oi, (r, rel, dl, W) in enumerate(_ords):
            if r == (L["o"], L["d"]) and rel <= L["dep"] + 1e-9 and L["arr"] <= dl + 1e-9:
                _x[(li, oi)] = pulp.LpVariable(f"xc_{li}_{oi}", lowBound=0)
    _p += 0
    _lv = defaultdict(list); _ov = defaultdict(list)
    for (li, oi), v in _x.items():
        _lv[li].append(v); _ov[oi].append(v)
    for li, L in enumerate(_ll):
        _p += pulp.lpSum(_lv[li]) == L["p"]
    for oi in range(len(_ords)):
        _p += pulp.lpSum(_ov[oi]) == _ords[oi][3]
    _p.solve(pulp.PULP_CBC_CMD(msg=0))
    print(f"[independent assignment LP, {MODEL} model] : {pulp.LpStatus[_p.status]}  "
          f"({'covers Appendix 2 exactly & on time' if pulp.LpStatus[_p.status]=='Optimal' else 'FAIL'})")

if __name__ == "__main__":
    main()
