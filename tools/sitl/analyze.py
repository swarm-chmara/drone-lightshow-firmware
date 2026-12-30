#!/usr/bin/env python3
"""analyze.py - tracking error of the stage 1 SITL flights.

For every GLOBAL_POSITION_INT sample the reference is evaluated at the same
vehicle time: t = time_boot_ms - t0, where t0 is the vehicle time of the first
setpoint. The error is the 3D distance between the reported position (EKF
estimate: lat/lon converted with geo.py, altitude above home) and the
reference. Window: from t = 0 to the end of the hold after the last point.

Input: a results directory written by fly.py (one subdirectory per variant).
Output in the same directory:
  <variant>/errors.csv   t, reference, position and error of every sample
  summary.csv            one row per variant
  summary.md             the same as a Markdown table, with the verdict
  tracking.png           top view, 3D error and altitude over time

Usage:
  analyze.py results/<run>
Exit code: 0 if at least one variant stays below the criterion, otherwise 1.
"""

import csv
import json
import math
import sys
from pathlib import Path
from typing import NamedTuple

from config import CONFIG
from geo import LocalFrame
from plot import plot_tracking
from trajectory import CircleTrajectory

SUMMARY_FIELDS = ["variant", "type_mask", "completed", "samples", "max_gap_ms",
                  "max_3d_m", "t_max_s", "rms_3d_m", "p95_3d_m", "max_h_m", "max_v_m",
                  "max_3d_traj_m", "lag_s", "max_path_m", "max_late_ms", "pass"]


class ErrorRow(NamedTuple):
    t: float  # s since the first setpoint, vehicle clock
    ref_e: float
    ref_n: float
    ref_u: float
    e: float
    n: float
    u: float
    err: float  # 3D
    err_h: float  # horizontal
    err_v: float  # vertical, signed (+ above the reference)


def percentile(values, q):
    """Nearest-rank percentile, q in 0..100."""
    s = sorted(values)
    return s[max(0, math.ceil(q / 100 * len(s)) - 1)]


def window_end(meta):
    return meta["trajectory"]["duration_s"] + meta["flight"]["hold_s"]


def compute_errors(meta, positions):
    """One ErrorRow per position sample inside the window 0..window_end."""
    traj = CircleTrajectory(**meta["trajectory"])
    frame = LocalFrame(meta["home"]["lat_e7"], meta["home"]["lon_e7"])
    t_end = window_end(meta)
    rows = []
    for p in positions:
        t = (int(p["time_boot_ms"]) - meta["t0_ms"]) / 1000.0
        if not 0.0 <= t <= t_end:
            continue
        ref = traj.sample(t).pos
        e, n = frame.to_en(int(p["lat_e7"]), int(p["lon_e7"]))
        u = int(p["relative_alt_mm"]) / 1000.0
        dh = math.hypot(e - ref.e, n - ref.n)
        dv = u - ref.u
        rows.append(ErrorRow(t, *ref, e, n, u, math.hypot(dh, dv), dh, dv))
    return rows


def lag_and_path(traj, rows, step_s=0.01, max_lag_s=3.0, max_lead_s=1.0):
    """Explains the error: (lag_s, max_path_m).

    lag_s: constant delay tau that minimises the RMS of |p(t) - r(t - tau)|
    during the trajectory, i.e. how late the copter flies. max_path_m: largest
    distance from a sample to the reference path, whatever the timing; the
    search stays within t - max_lag_s .. t + max_lead_s so laps never mix.
    The reference is tabulated every step_s (at 3 m/s: 3 cm).
    """
    n_lag, n_lead = round(max_lag_s / step_s), round(max_lead_s / step_s)
    count = round((traj.duration_s + max_lead_s + max_lag_s) / step_s) + 1
    grid = [traj.sample(k * step_s - max_lag_s).pos for k in range(count)]
    pts = [(min(round(r.t / step_s) + n_lag, count - 1), r.e, r.n, r.u, r.t) for r in rows]

    def d2(k, e, n, u):
        g = grid[k]
        return (g[0] - e) ** 2 + (g[1] - n) ** 2 + (g[2] - u) ** 2

    during = [p for p in pts if p[4] <= traj.duration_s]
    lag = min(range(-n_lead, n_lag + 1),
              key=lambda j: sum(d2(i - j, e, n, u) for i, e, n, u, _ in during))
    path = max(min(d2(k, e, n, u) for k in range(max(i - n_lag, 0), min(i + n_lead, count - 1) + 1))
               for i, e, n, u, _ in pts)
    return lag * step_s, math.sqrt(path)


def summarize(meta, rows, setpoints, acceptance):
    duration = meta["trajectory"]["duration_s"]
    out = {"variant": meta["variant"], "type_mask": meta["type_mask"],
           "completed": meta["completed"], "samples": len(rows), "pass": False}
    if not rows:
        return out
    lag_s, max_path_m = lag_and_path(CircleTrajectory(**meta["trajectory"]), rows)
    err = [r.err for r in rows]
    i_max = max(range(len(err)), key=err.__getitem__)
    # The peak is only trusted if the samples cover the whole window: the gaps
    # include the edges, so a stream that stops early shows as a long gap.
    edges = [0.0] + [r.t for r in rows] + [window_end(meta)]
    max_gap_s = max(b - a for a, b in zip(edges, edges[1:], strict=False))
    late = [float(s["sent_ms"]) - float(s["due_ms"]) for s in setpoints]
    out.update({
        "max_gap_ms": round(max_gap_s * 1000),
        "max_3d_m": round(err[i_max], 3), "t_max_s": round(rows[i_max].t, 2),
        "rms_3d_m": round(math.sqrt(sum(x * x for x in err) / len(err)), 3),
        "p95_3d_m": round(percentile(err, 95), 3),
        "max_h_m": round(max(r.err_h for r in rows), 3),
        "max_v_m": round(max(abs(r.err_v) for r in rows), 3),
        "max_3d_traj_m": round(max(r.err for r in rows if r.t <= duration), 3),
        "lag_s": round(lag_s, 2), "max_path_m": round(max_path_m, 3),
        "max_late_ms": round(max(late), 1) if late else None,
        "pass": (bool(meta["completed"]) and max_gap_s <= acceptance.max_sample_gap_s
                 and err[i_max] < acceptance.max_error_m),
    })
    return out


def read_csv(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def write_errors(path, rows):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "ref_e", "ref_n", "ref_u", "e", "n", "u", "err_3d", "err_h", "err_v"])
        for r in rows:
            w.writerow([f"{x:.4f}" for x in r])


def write_summary(out_dir, summaries, verdict):
    with open(out_dir / "summary.csv", "w", newline="") as f:
        w = csv.DictWriter(f, SUMMARY_FIELDS)
        w.writeheader()
        w.writerows(summaries)
    lines = ["| " + " | ".join(SUMMARY_FIELDS) + " |", "|" + "---|" * len(SUMMARY_FIELDS)]
    for s in summaries:
        lines.append("| " + " | ".join(str(s.get(k, "")) for k in SUMMARY_FIELDS) + " |")
    (out_dir / "summary.md").write_text("\n".join(lines) + f"\n\n{verdict}\n")


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if len(argv) != 1:
        sys.exit(__doc__)
    out_dir = Path(argv[0])
    acceptance = CONFIG.acceptance
    criterion = acceptance.max_error_m
    summaries, flights = [], []
    for meta_path in sorted(out_dir.glob("*/meta.json")):
        meta = json.loads(meta_path.read_text())
        rows = []
        if "t0_ms" in meta:
            rows = compute_errors(meta, read_csv(meta_path.parent / "positions.csv"))
            write_errors(meta_path.parent / "errors.csv", rows)
            if rows:
                flights.append((meta, rows))
        setpoints = read_csv(meta_path.parent / "setpoints.csv")
        summaries.append(summarize(meta, rows, setpoints, acceptance))
    passed = [s["variant"] for s in summaries if s["pass"]]
    rule = (f"max 3D error below {criterion:g} m, flight completed, no sample gap over "
            f"{acceptance.max_sample_gap_s * 1000:g} ms")
    verdict = (f"PASS ({rule}): {', '.join(passed)}" if passed
               else f"FAIL: no variant meets: {rule}")
    write_summary(out_dir, summaries, verdict)
    if flights:
        plot_tracking(out_dir / "tracking.png", flights, criterion)
    print((out_dir / "summary.md").read_text())
    print(f"results: {out_dir}")
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
