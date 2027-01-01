"""Check that docs/js/adlab.js reproduces the Python simulation. Run: python tests/test_viewer.py (needs Node.js)."""
import itertools
import json
import pathlib
import re
import subprocess
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

ROOT = pathlib.Path(__file__).parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "02_control" / "02_pure_pursuit")]

from adlab.path import lane_change, s_curve, straight
from adlab.simulation import CONTROL_DT, simulate
from adlab.vehicle import State, VehicleParams
from pure_pursuit import PurePursuit
from run import critical_time_with_delay

PATHS = {"straight": straight, "lane_change": lane_change, "s_curve": s_curve}
CASES = [dict(path=p, v=v, lookahead=ld, lag=lag, y0=y0)
         for p, v, ld, lag, y0 in itertools.product(PATHS, (5.0, 10.0, 20.0), (1.5, 5.0, 20.0), (0.2, 0.4), (0.0, 0.5))]
LAGS = [0.05, 0.1, 0.2, 0.3, 0.5]
SCRIPT = """
const A = require(process.argv[1]);
const { cases, lags } = JSON.parse(require("fs").readFileSync(0, "utf8"));
const runs = cases.map((c) => A.simulate(A.purePursuit(A.PARAMS.wheelbase, c.lookahead), A.paths[c.path](),
  { y: c.y0, v: c.v }, { ...A.PARAMS, steerLag: c.lag }).map((r) => [r.x, r.y, r.yaw, r.steer, r.lateral, r.heading]));
console.log(JSON.stringify({ runs, critical: lags.map((lag) => A.criticalLookaheadTime(lag)) }));
"""


def boundary_points_match():
    """The measured points drawn in the viewers must be the ones in results/tables.md."""
    for topic in ("01_pid", "02_pure_pursuit", "03_stanley"):
        viewer = (ROOT / "docs" / topic[3:] / "viewer.js").read_text(encoding="utf-8")
        shown = json.loads(re.search(r"PYTHON_BOUNDARY = (.*);", viewer).group(1))
        tables = (ROOT / "02_control" / topic / "results" / "tables.md").read_text(encoding="utf-8")
        table = re.search(r"## 안정 경계[^\n]*\n(.*?)(?=\n## |\Z)", tables, re.S).group(1)
        if shown != [[float(v), float(m)] for v, m in re.findall(r"^\| ([\d.]+) \|.*\| ([\d.]+) \|$", table, re.M)]:
            print(f"FAIL {topic}: the viewer's boundary points differ from results/tables.md")
            return False
    return True


def drive(case, nudge=0.0):
    log = simulate(PurePursuit(VehicleParams().wheelbase, case["lookahead"]), PATHS[case["path"]](),
                   State(y=case["y0"] + nudge, v=case["v"]), VehicleParams(steer_lag=case["lag"]))
    return np.column_stack([log.x, log.y, log.yaw, log.steer, log.lateral_error, log.heading_error])


def first_split(a, b, limit):
    """Index of the first control step at which two runs differ by more than limit."""
    n = min(len(a), len(b))
    split = np.flatnonzero(np.abs(a[:n] - b[:n]).max(axis=1) > limit)
    return int(split[0]) if split.size else (n if len(a) == len(b) else n - 1)


def check(task):
    """Unstable runs amplify rounding, so JavaScript must agree for as long as Python agrees with a nudged copy of itself."""
    case, javascript = task
    python, javascript = drive(case), np.array(javascript)
    predictable = min(first_split(python, drive(case, nudge), 1e-6) for nudge in (1e-12, -1e-12))
    return first_split(python, javascript, 1e-6), predictable, len(python)


if __name__ == "__main__":
    answer = json.loads(subprocess.run(["node", "-e", SCRIPT, str(ROOT / "docs" / "js" / "adlab.js")], check=True,
                                       input=json.dumps({"cases": CASES, "lags": LAGS}), capture_output=True, text=True).stdout)
    with ProcessPoolExecutor() as pool:
        checks = list(pool.map(check, zip(CASES, answer["runs"])))
    bad = [(case, c) for case, c in zip(CASES, checks) if c[0] < c[1]]
    for case, (agreed, predictable, total) in bad:
        print(f"FAIL {case}: agrees for {agreed} steps, Python predictable for {predictable} of {total}")
    full = sum(agreed == total for agreed, _, total in checks)
    critical = max(abs(critical_time_with_delay(lag, CONTROL_DT / 2.0) - value) for lag, value in zip(LAGS, answer["critical"]))
    print(f"{full}/{len(CASES)} runs agree to the end, {len(CASES) - full - len(bad)} unstable runs agree while predictable, "
          f"{len(bad)} fail; stability boundary differs by {critical:.0e}")
    points = boundary_points_match()
    print("measured boundary points match results/tables.md:", points)
    sys.exit(int(bool(bad) or critical > 1e-6 or not points))
