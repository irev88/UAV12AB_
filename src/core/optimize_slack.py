"""Maximise the true minimum deadline margin for a fixed deployment.

This replaces the previous diagnostic that read slack from an earliest-departure
solution.  Use it only after fixing fleet size and the optimal ferry count.
"""
import json
from core import build_milp as B
from core.paths import RESULTS

CAND=[(3,2,2),(2,3,2),(3,3,1)]
results={}
for sp in CAND:
    prob,status,_,elapsed,*_=B.build(
        fixed_init=dict(zip('ABC',sp)), fix_empty=0,
        objective='slack', DT=30, time_limit=600)
    theta=getattr(prob, '_min_deadline_slack', None)
    results[str(sp)]={
        'status':status,
        'max_min_deadline_slack_min': None if theta is None or theta.value() is None else round(theta.value()/60,3),
        'grid_seconds':30,
        'turnaround_seconds':B.TURNAROUND,
        'elapsed_seconds':round(elapsed,2),
    }
    print(sp, results[str(sp)])
json.dump(results,open(RESULTS / 'maxmin_slack.json','w'),indent=2)
