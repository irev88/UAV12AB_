"""Canonical project paths used by runnable workflows."""
from pathlib import Path
ROOT = Path(__file__).resolve().parents[2]
DATA = ROOT / "data"
SCHEDULES = DATA / "schedules"
RESULTS = DATA / "results"
FIGURES = ROOT / "assets" / "figures"
REPORTS = ROOT / "docs" / "reports"
for path in (SCHEDULES, RESULTS, FIGURES, REPORTS):
    path.mkdir(parents=True, exist_ok=True)
