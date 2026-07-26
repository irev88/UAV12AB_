# UAV12AB — Task 2, Part 1 UAV fleet sizing and scheduling

This repository contains a reproducible mathematical-programming study of the
three-location UAV delivery problem. The **preferred result** is a verified
**6-UAV** schedule under the literal, same-route cargo-consolidation reading:
items from different orders may share a direct flight only when each item has
been released and reaches its destination inside its own two-hour deadline.
The verified initial deployment is `(A, B, C) = (3, 2, 1)`.

The historical **7-UAV** result is retained only as a no-cross-order-
consolidation benchmark, not as the main answer.

## Repository layout

```text
src/
  core/        active optimisation models, verification, shared paths
  workflows/   schedule/table/figure generation workflows
  analysis/    sensitivity studies and exploratory analyses
  legacy/      superseded 7-UAV restricted-policy utilities

data/
  schedules/   generated schedules used by verifiers
  results/     solver and sensitivity-study outputs
assets/
  figures/     report figures
  logs/        historical solver/build output
docs/
  problem/     supplied competition statement and appendices
  reports/     LaTeX reports and generated report tables
  notes/       modelling decisions and revision notes
tools/         local helper binaries
```

## Install and run

Use Python 3.10+ and install the two runtime dependencies:

```bash
python -m pip install pulp matplotlib
export PYTHONPATH="$PWD/src"
```

Generate and verify the preferred plan:

```bash
python -m core.reproduce6
python -m core.extract6
python -m core.verify6
```

`core.extract6` writes the canonical schedule to
`data/schedules/consolidated6.json`, the table to `docs/reports/`, and the Gantt
chart to `assets/figures/figs2/`.

## Assumptions and limitations

- Payload is at most 10 kg; consolidation is restricted to direct same-route
  flights involving adjacent hourly demand waves.
- Each flight has a **30-second** automated battery-swap/turnaround.
- Departures use a **60-second time grid** for computational tractability;
  readiness is rounded upward. Returned schedules are feasible under the
  assumptions, but continuous-time optimum may be better.
- `W_MIN=900` seconds is a planning buffer for retained departure flexibility
  of a merged flight, not a competition parameter or loading time. See
  `docs/notes/REVISION_NOTES.md`.
- `core.optimize_slack` contains the correct max-min deadline-margin objective;
  it is more computationally demanding than the normal fleet-size solve.

## Reports

- `docs/reports/method_report.tex`: preferred 6-UAV mathematical model.
- `docs/reports/reproduce6_math.tex`: explanation of the executable model.
- `docs/reports/report.tex`: legacy restricted no-consolidation benchmark.
- `docs/notes/REVISION_NOTES.md`: decision log and interpretation changes.

## Rebuilding reports

The checked-in PDFs are historical renderings. Rebuild from the `.tex` sources in `docs/reports/` after installing a working LaTeX engine; the sources reference figures under `assets/figures/`.
