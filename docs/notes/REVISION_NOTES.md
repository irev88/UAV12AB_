# Revision notes: Task 2, Part 1

## Preferred result
The preferred interpretation is that items from different orders may share a
**direct flight on the same route** when each item is released before departure
and arrives by its own two-hour deadline.  Under this interpretation the
verified plan in `reproduce6.py` / `consolidated6.json` uses **6 UAVs**, initially
placed `(A,B,C)=(3,2,1)`, with 79 loaded flights and one empty repositioning
flight.  `verify6.py` independently checks demand coverage, capacity, timing,
continuity, 30-second turnaround, and battery feasibility.

The 7-UAV plan is retained only as a **restricted benchmark** that prohibits
cross-order consolidation.  It is not the main answer to the literal task.

## What `W_MIN` means
A merged flight containing cargo released in adjacent hours `h` and `h+1` may
leave only after the later release, and must arrive before the earlier deadline.
Its legal departure interval is

`[release(h+1), deadline(h) - flight_time]`,

whose length is `3600 - flight_time` seconds. `W_MIN` requires this interval to
be at least a chosen amount. It is **not flight time, loading time, or a problem
given**; it is a planning-policy buffer that avoids forcing the schedule to
select an almost unique departure instant. The reported plan uses 900 s (15 min)
of retained choice. The sweep found 6-UAV feasibility at 600 s and 900 s; 900 s
is selected for more dispatch flexibility. A fully integrated cargo-assignment
MILP is documented in `method_report.tex` as the stronger future formulation.

## Turnaround and grid limitation
The code now uses a **30-second** battery-swap/turnaround (`TURNAROUND` / `SWAP`)
after every flight. Departures are on a 60-second grid for computational
tractability, with readiness rounded upward. Thus every returned schedule is
continuous-time feasible under the stated assumptions, but a continuous-time
optimum could be better; fleet optimality is for the 60-second model unless a
finer/continuous solve confirms it.

## Robust deployment comparison
The earlier comparison used slack observed in an earliest-departure schedule.
That does not prove max-min robustness. `build_milp.py` now has objective
`'slack'`, which maximises an explicit minimum deadline-margin variable after
fleet and ferry count are fixed. `optimize_slack.py` runs that valid comparison.
It can be substantially harder than the standard fleet MILP, so it is kept as a
separate analysis script with a configurable solver limit.
