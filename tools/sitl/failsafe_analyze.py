#!/usr/bin/env python3
"""failsafe_analyze.py - stage 2: reaction, timing and drift of every run.

Input: a results directory of failsafe.py (one subdirectory per run, with the
observer's files and board/). Output in the same directory: summary.csv and
summary.md, one row per run with the verdict for a) at the end, and
failsafe.png, the paths from the failure to the touchdown (failsafe_plot.py).

All times are vehicle times. Positions are the true positions of the simulated
copter (SIM_STATE), not the EKF estimate, which is wrong after a GPS loss; the
EKF error at touchdown is a column of its own.

  injection  the kill, the change of the SITL parameter, the forced disarm or
             the first runaway target; for "stop" the last setpoint sent
  reaction   the first change of flight mode or arming state after the
             injection that the board did not command itself
  touchdown  SITL's "SIM Hit ground" after takeoff; its speed is the impact
  drift      horizontal distance from the true position at the injection to
             the touchdown; excursion: the largest such distance on the way.
             Until the reaction the copter may still fly its trajectory (c, d),
             so the drift from the reaction to the touchdown is listed too
  landed     touchdown in LAND at no more than landing_max_speed_mps, then
             disarmed

Usage:
  failsafe_analyze.py results/<run>
Exit code: 0 every run is valid and every kill run landed after a failsafe
LAND, 1 otherwise.
"""

import csv
import json
import math
import sys
from pathlib import Path

from config import COPTER_MODE_GUIDED, COPTER_MODE_LAND, CONFIG
from failsafe_plot import plot_runs
from geo import LocalFrame

FIELDS = ["run", "task", "variant", "inject_t_s", "phase", "reaction", "reaction_s",
          "since_heartbeat_s", "touchdown_s", "impact_mps", "drift_m", "excursion_m",
          "reaction_drift_m", "ekf_error_m", "outcome", "details", "fc_messages", "valid"]
# heartbeats the autopilot may forward besides its own (sysid 1): only the board
BOARD_SOURCE = f"{CONFIG.flight.sysid}/{CONFIG.flight.compid}"


# --- pure functions ---------------------------------------------------------

def first(items, cond):
    return next((x for x in items if cond(x)), None)


def injection(scenario, events, board_events):
    """(vehicle ms, how) of the failure, or None if it did not happen."""
    if scenario["kill"] or scenario["sim_fault"]:
        e = first(events, lambda e: e.get("kind") == "inject")
        return (e["vehicle_ms"], e["how"]) if e else None
    e = first(board_events, lambda e: e.get("kind") == "fault")
    if e is None:
        return None
    if e["fault"] == "stop" and e.get("last_sent_ms") is not None:
        return e["last_sent_ms"], "stop"  # the stream went silent after this setpoint
    return e["vehicle_ms"], e["fault"]


def reaction(events, inject_ms, board_land_ms=None):
    """(vehicle ms, text) of the first mode or arming change away from GUIDED and
    armed after the injection, unless the board commanded it (LAND at the end)."""
    for e in events:
        if e.get("kind") != "state" or e["vehicle_ms"] is None or e["vehicle_ms"] < inject_ms:
            continue
        if board_land_ms is not None and e["vehicle_ms"] >= board_land_ms:
            return None
        if not e["armed"]:
            return e["vehicle_ms"], "disarmed"
        if e["mode"] != COPTER_MODE_GUIDED:
            return e["vehicle_ms"], "LAND" if e["mode"] == COPTER_MODE_LAND else str(e["mode"])
    return None


def touchdown(events, airborne_ms):
    e = first(events, lambda e: e.get("kind") == "touchdown" and e["vehicle_ms"] is not None
              and e["vehicle_ms"] > airborne_ms)
    return (e["vehicle_ms"], e["speed_mps"]) if e else None


def state_at(events, ms):
    """(mode, armed) in effect at vehicle time ms."""
    mode = armed = None
    for e in events:
        if e.get("kind") == "state" and e["vehicle_ms"] is not None and e["vehicle_ms"] <= ms:
            mode, armed = e["mode"], e["armed"]
    return mode, armed


def nearest(rows, ms):
    """The row (ms, ...) closest in time; rows sorted by time."""
    return min(rows, key=lambda r: abs(r[0] - ms)) if rows else None


def drift(track, inject_ms, end_ms):
    """(drift, excursion) in metres over the track (ms, east, north, ...)."""
    start, end = nearest(track, inject_ms), nearest(track, end_ms)
    way = [r for r in track if inject_ms <= r[0] <= end_ms] or [end]
    dist = [math.hypot(r[1] - start[1], r[2] - start[2]) for r in way]
    return math.hypot(end[1] - start[1], end[2] - start[2]), max(dist)


def stop_time(track, from_ms, speed_mps=0.1, hold_ms=1000):
    """First time after from_ms from which the horizontal speed stays below
    speed_mps for hold_ms; track rows are (ms, east, north, up, v_east, v_north)."""
    since = None
    for r in track:
        if r[0] < from_ms:
            continue
        if math.hypot(r[4], r[5]) < speed_mps:
            since = r[0] if since is None else since
            if r[0] - since >= hold_ms:
                return since
        else:
            since = None
    return None


def phase(t_s, traj, climbing):
    """Part of the flight at trajectory time t_s (None: before the trajectory)."""
    if t_s is None or t_s < 0:
        return "climb" if climbing else "hover"
    if t_s < traj.ramp_s:
        return "speeding up"
    if t_s <= traj.duration_s - traj.ramp_s:
        return "cruise"
    return "slowing down" if t_s <= traj.duration_s else "final hold"


def outcome(touch, mode_at_touch, disarmed_after, max_speed):
    if touch is None:
        return "no touchdown"
    if mode_at_touch == COPTER_MODE_LAND and touch[1] <= max_speed and disarmed_after:
        return "landed"
    return "fell" if touch[1] > max_speed else "touched down"


# --- one run ----------------------------------------------------------------

def read_jsonl(path, problems):
    if not path.exists():
        return []
    out = []
    for line in path.read_text().splitlines():
        try:
            out.append(json.loads(line))
        except json.JSONDecodeError:  # a process killed while writing
            problems.append(f"{path.parent.name}/{path.name}: unreadable line")
    return out


def read_rows(path):
    if not path.exists():
        return []
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def load_tracks(run_dir):
    """True track (ms, e, n, up, v_east, v_north) and EKF track (ms, e, n, up),
    east/north from where the copter stood at the start of the run."""
    truth = [r for r in read_rows(run_dir / "truth.csv") if r["vehicle_ms"]]
    if not truth:
        return None, [], []
    home = LocalFrame(int(truth[0]["lat_e7"]), int(truth[0]["lon_e7"]))
    ground = float(truth[0]["alt_m"])
    true_track = [(float(r["vehicle_ms"]), *home.to_en(int(r["lat_e7"]), int(r["lon_e7"])),
                   float(r["alt_m"]) - ground, float(r["ve"]), float(r["vn"])) for r in truth]
    ekf_track = [(float(r["time_boot_ms"]), *home.to_en(int(r["lat_e7"]), int(r["lon_e7"])),
                  int(r["relative_alt_mm"]) / 1000) for r in read_rows(run_dir / "positions.csv")]
    return home, true_track, ekf_track


def scenario_details(meta, track, home, inject_ms, react, board_events, run_dir, end_ms):
    """One sentence on what matters for this scenario."""
    if meta["board_fault"] == "disarm":
        return f"motors stopped {nearest(track, inject_ms)[3]:.1f} m above the ground"
    if meta["board_fault"] == "runaway":
        radius = meta["params"]["FENCE_RADIUS"]
        way = [r for r in track if inject_ms <= r[0] <= end_ms]
        cross = first(way, lambda r: math.hypot(r[1], r[2]) >= radius)
        if cross is None:
            stop = stop_time(track, inject_ms)
            far = max(math.hypot(r[1], r[2]) for r in way)
            return (f"fence ({radius:g} m) not crossed: at most {far:.1f} m from home"
                    + (f", stopped {(stop - inject_ms) / 1000:.1f} s after the runaway began"
                       if stop else ""))
        outside = max(math.hypot(r[1], r[2]) for r in way) - radius
        return (f"fence ({radius:g} m) crossed {(cross[0] - inject_ms) / 1000:.1f} s after the "
                f"runaway began, at most {outside:.1f} m outside")
    if meta["board_fault"] == "stop":
        stop = stop_time(track, inject_ms)
        sent = read_rows(run_dir / "board" / "setpoints.csv")
        if stop is None or not sent:
            return "did not stop"
        target = home.to_en(int(sent[-1]["lat_e7"]), int(sent[-1]["lon_e7"]))
        at = nearest(track, stop)
        past = math.hypot(at[1] - target[0], at[2] - target[1])
        land = first(board_events, lambda e: e.get("kind") == "land")
        quiet = f"; no failsafe in {(land['vehicle_ms'] - inject_ms) / 1000:.0f} s" \
            if land and react is None else ""
        return (f"stopped {(stop - inject_ms) / 1000:.1f} s after the last setpoint, "
                f"{past:.1f} m from its target{quiet}")
    if meta["sim_fault"]:
        return "SITL: " + ", ".join(f"{n} = {v:g}" for n, v in meta["sim_fault"])
    return ""


def analyze_run(run_dir, cfg):
    """(summary row, data for the figure or None); row["valid"] is "ok" or what
    is wrong with the run."""
    fs, f = cfg.failsafe, cfg.flight
    meta = json.loads((run_dir / "meta.json").read_text())
    row = {k: "" for k in FIELDS}
    row.update(run=meta["run"], task=meta["task"], variant=meta["variant"])
    problems = [] if meta["completed"] else [f"run failed: {meta['error']}"]
    foreign = [s for s in meta.get("heartbeat_sources", {})
               if not s.startswith("1/") and s != BOARD_SOURCE]
    if foreign:
        problems.append("heartbeats also from " + ", ".join(foreign))
    events = read_jsonl(run_dir / "events.jsonl", problems)
    board_events = read_jsonl(run_dir / "board" / "events.jsonl", problems)
    home, track, ekf = load_tracks(run_dir)
    airborne = first(events, lambda e: e.get("kind") == "airborne")
    inj = injection(meta, events, board_events)
    if not track or airborne is None or inj is None:
        problems.append("no true track" if not track else
                        "no takeoff" if airborne is None else "failure not injected")
        row.update(outcome="-", valid="; ".join(problems))
        return row, None
    inject_ms, _ = inj
    board_land = first(board_events, lambda e: e.get("kind") == "land")
    board_land_ms = board_land["vehicle_ms"] if board_land else None
    if meta["kill"] and board_land_ms is not None and board_land_ms < inject_ms:
        problems.append("killed after the board's own LAND")
    t0 = first(board_events, lambda e: e.get("kind") == "t0")
    t_s = (inject_ms - t0["t0_ms"]) / 1000 if t0 else None
    at_inject = nearest(ekf, inject_ms)
    climbing = at_inject is not None and at_inject[3] < f.takeoff_alt_m - f.takeoff_tolerance_m
    react = reaction(events, inject_ms, board_land_ms)
    touch = touchdown(events, airborne["vehicle_ms"])
    end_ms = touch[0] if touch else track[-1][0]
    drift_m, excursion_m = drift(track, inject_ms, end_ms)
    row.update(inject_t_s="" if t_s is None else f"{t_s:.1f}",
               phase=phase(t_s, cfg.trajectory, climbing),
               reaction=react[1] if react else "none",
               reaction_s=f"{(react[0] - inject_ms) / 1000:.2f}" if react else "",
               drift_m=f"{drift_m:.2f}", excursion_m=f"{excursion_m:.2f}")
    if react:
        row["reaction_drift_m"] = f"{drift(track, react[0], end_ms)[0]:.2f}"
    if react and meta["kill"]:
        heartbeats = [float(r["vehicle_ms"]) for r in read_rows(run_dir / "board_heartbeats.csv")
                      if r["vehicle_ms"] and float(r["vehicle_ms"]) <= react[0]]
        if heartbeats:
            row["since_heartbeat_s"] = f"{(react[0] - heartbeats[-1]) / 1000:.2f}"
    if touch:
        mode_at_touch, _ = state_at(events, touch[0])
        disarmed_after = any(e.get("kind") == "state" and not e["armed"] and e["vehicle_ms"]
                             and e["vehicle_ms"] >= touch[0] for e in events)
        truth_at, ekf_at = nearest(track, touch[0]), nearest(ekf, touch[0])
        if ekf_at is not None:
            error = math.hypot(ekf_at[1] - truth_at[1], ekf_at[2] - truth_at[2])
            row["ekf_error_m"] = f"{error:.2f}"
        row.update(touchdown_s=f"{(touch[0] - inject_ms) / 1000:.2f}",
                   impact_mps=f"{touch[1]:.2f}",
                   outcome=outcome(touch, mode_at_touch, disarmed_after,
                                   fs.landing_max_speed_mps))
    else:
        row["outcome"] = outcome(None, None, False, fs.landing_max_speed_mps)
    window_end = react[0] + 1000 if react else end_ms
    texts = [e["text"].removeprefix("FC: ") for e in events
             if e.get("kind") == "statustext" and e["vehicle_ms"]
             and inject_ms <= e["vehicle_ms"] <= window_end]
    row["fc_messages"] = " | ".join(texts[:3])
    row["details"] = scenario_details(meta, track, home, inject_ms, react, board_events,
                                      run_dir, end_ms)
    row["valid"] = "; ".join(problems) or "ok"
    marks = {"task": meta["task"], "scenario": meta["scenario"], "variant": meta["variant"],
             "track": track, "ekf": ekf, "inject_ms": inject_ms,
             "react_ms": react[0] if react else None, "touch_ms": touch[0] if touch else None,
             "fence_m": meta["params"].get("FENCE_RADIUS")}
    return row, marks


# --- the whole results directory --------------------------------------------

def kill_verdict(rows):
    kills = [r for r in rows if r["task"] == "a"]
    good = [r for r in kills if r["valid"] == "ok" and r["outcome"] == "landed"
            and r["reaction"] == "LAND"]
    invalid = [r["run"] for r in rows if r["valid"] != "ok"]
    ok = len(good) == len(kills) and not invalid
    text = (f"a) {len(good)}/{len(kills)} kills ended in a failsafe LAND and a landing"
            if kills else "a) not run")
    if invalid:
        text += "; invalid runs: " + ", ".join(invalid)
    return ok, ("PASS: " if ok else "FAIL: ") + text


def write_summary(out_dir, rows, verdict):
    with open(out_dir / "summary.csv", "w", newline="") as f:
        w = csv.DictWriter(f, FIELDS)
        w.writeheader()
        w.writerows(rows)
    lines = ["| " + " | ".join(FIELDS) + " |", "|" + "---|" * len(FIELDS)]
    lines += ["| " + " | ".join(str(r[k]) for k in FIELDS) + " |" for r in rows]
    (out_dir / "summary.md").write_text("\n".join(lines) + f"\n\n{verdict}\n")


def run_dirs(out_dir):
    """Runs in the order of plan.json, else by name."""
    plan = out_dir / "plan.json"
    if plan.exists():
        names = [r[0] for r in json.loads(plan.read_text())["runs"]]
        return [out_dir / n for n in names if (out_dir / n / "meta.json").exists()]
    return sorted(p.parent for p in out_dir.glob("*/meta.json"))


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if len(argv) != 1:
        sys.exit(__doc__)
    out_dir = Path(argv[0])
    results = [analyze_run(d, CONFIG) for d in run_dirs(out_dir)]
    rows = [row for row, _ in results]
    ok, verdict = kill_verdict(rows)
    write_summary(out_dir, rows, verdict)
    traj = CONFIG.trajectory
    circle = [traj.sample(k * 0.1).pos[:2] for k in range(round(traj.duration_s / 0.1) + 1)]
    marks = [m for _, m in results if m is not None]
    if marks:
        plot_runs(out_dir / "failsafe.png", marks, circle)
    print((out_dir / "summary.md").read_text())
    print(f"results: {out_dir}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
