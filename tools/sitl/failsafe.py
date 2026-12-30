#!/usr/bin/env python3
"""failsafe.py - stage 2: how ArduCopter 4.7.3 reacts to failures, measured in SITL.

Every run starts a fresh SITL with the flight controller's parameter file and
the SITL overrides. failsafe.py connects to SERIAL0 as an observer (sysid 250)
that never sends a heartbeat, so only the board can keep the GCS failsafe from
triggering. It checks that every parameter is in effect, starts board.py on
SERIAL1, injects the failure and records the flight (observer.py) until the
vehicle is disarmed on the ground. failsafe_analyze.py then makes the table.

Scenarios (letters of the stage 2 task):
  kill             a) board.py killed (SIGKILL) at a random moment of the flight
  stop-pos         b) setpoints stop, the heartbeat continues; position only
  stop-posvel      b) the same with position and velocity
  stop-posvel-gt1  b) the same with GUID_TIMEOUT 1 s (extra input for stage 6)
  battery          c) the simulated pack drops below BATT_LOW_VOLT
  gps              d) the simulated GPS is switched off
  fence-pos        e) the targets fly out of the geofence; position only
  fence-posvel     e) the same with position and velocity
  disarm           f) motors stopped in flight: ARM_DISARM with param2 21196

Usage (normally through run.sh failsafe ...):
  failsafe.py [--scenarios NAME ...] [--kills N] [--seed N] [--out DIR] [--sitl-dir DIR]
Exit code: 0 every kill ended in a landing and every run was recorded,
1 not every kill ended in a landing, 2 wrong arguments, 3 setup failed
(parameter files, SITL download), 4 a run could not be completed.
"""

import argparse
import datetime as dt
import json
import random
import subprocess
import sys
import time
from dataclasses import asdict
from pathlib import Path

import failsafe_analyze
from config import CONFIG, SITL_DIR
from fetch_sitl import FetchError, ensure_sitl
from fly import read_param_files
from observer import FlightLog
from parm import ParmError, check_params, same_value
from scenarios import SCENARIOS, plan_runs
from sitl import Sitl, SitlError
from vehicle import MAV, Vehicle

BOARD = SITL_DIR / "board.py"


class RunError(RuntimeError):
    pass


def set_checked(vehicle, name, value, timeout_s):
    got = vehicle.set_param(name, value, timeout_s)
    if got is None or not same_value(value, got):
        raise RunError(f"{name} not set to {value:g} (vehicle reports {got})")


def start_board(scn, url, out_dir, fs):
    cmd = [sys.executable, str(BOARD), "--connect", url, "--variant", scn.variant,
           "--out", str(out_dir)]
    if scn.board_fault:
        cmd += ["--fault", scn.board_fault, "--fault-at", f"{fs.fault_at_s:g}",
                "--observe", f"{fs.observe_s:g}"]
    out_dir.mkdir()
    log = open(out_dir / "board.log", "wb")
    proc = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=log,
                            stderr=subprocess.STDOUT, start_new_session=True)
    return proc, log, cmd


def stop_process(proc, timeout_s=5.0):
    if proc.poll() is None:
        proc.terminate()
        try:
            proc.wait(timeout=timeout_s)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()


def watch(obs, log, board, scn, kill_delay, fs, ack_s, deadline):
    """Injects the failure after takeoff and returns once the vehicle is
    disarmed, has touched the ground and the board has exited."""
    airborne = disarmed = None
    injected = board_done = False
    while True:
        obs.pump(0.02)
        now = time.monotonic()
        if now > deadline:
            raise RunError(f"run not finished within {fs.run_timeout_s:.0f} s")
        if not board_done and board.poll() is not None:
            board_done = True
            log.event(f"board exited with code {board.returncode}", now, kind="board_exit",
                      code=board.returncode)
        if airborne is None:
            p = obs.position
            if obs.armed and p is not None and p.relative_alt / 1000 >= fs.airborne_alt_m:
                airborne = now
                log.event("airborne", now, kind="airborne")
            elif board_done:
                raise RunError("the board exited before takeoff, see board/board.log")
            continue
        if not injected and scn.kill and now >= airborne + kill_delay:
            injected = True
            if board.poll() is None:
                board.kill()
                log.event(f"board killed (SIGKILL) {kill_delay:.2f} s after airborne", now,
                          kind="inject", how="kill")
            else:  # no inject event: the analysis marks the run invalid
                log.event("the board exited before its kill moment", now)
        elif not injected and scn.sim_fault and now >= airborne + fs.sim_fault_after_airborne_s:
            for name, value in scn.sim_fault:
                set_checked(obs, name, value, ack_s)
            injected = True
            log.event(", ".join(f"{n} = {v:g}" for n, v in scn.sim_fault), now,
                      kind="inject", how="param", params=dict(scn.sim_fault))
        if obs.armed:
            disarmed = None
            continue
        disarmed = disarmed or now
        touched = any(t > airborne for t in log.touchdowns)
        if (touched and board_done) or now > disarmed + fs.after_disarm_s:
            break
    obs.pump(1.0)  # what is still on the way


def run_one(run_name, scn_name, kill_delay, out_dir, sitl_files, cfg, expected):
    scn, fs, f = SCENARIOS[scn_name], cfg.failsafe, cfg.flight
    ack_s = f.command_ack_timeout_s
    out_dir.mkdir(parents=True)
    binary, defaults = sitl_files
    sitl = Sitl(binary, [defaults, *cfg.sitl.param_files], out_dir / "sitl", cfg.sitl)
    meta = {"run": run_name, "scenario": scn_name, **asdict(scn), "kill_delay_s": kill_delay,
            "sitl_command": sitl.command, "params": expected, "failsafe": asdict(fs),
            "flight": asdict(f), "started_utc": dt.datetime.now(dt.UTC).isoformat(),
            "completed": False, "error": None}
    obs = log = board = board_log = None
    try:
        deadline = time.monotonic() + fs.run_timeout_s
        sitl.start()
        obs = Vehicle(sitl.url, fs.observer_sysid, fs.observer_compid, out_dir / "observer.tlog",
                      heartbeat_period_s=None)
        obs.liveness = sitl.check_alive
        log = FlightLog(out_dir, obs, f.sysid)
        obs.on_message = log.message
        obs.wait_heartbeat(f.connect_timeout_s)
        for name, hz in fs.telemetry_hz:
            if obs.set_message_rate(getattr(MAV, f"MAVLINK_MSG_ID_{name}"), hz,
                                    ack_s) != MAV.MAV_RESULT_ACCEPTED:
                raise RunError(f"{name} stream refused")
        problems = check_params(expected, lambda name: obs.get_param(name, ack_s))
        if problems:
            raise RunError("parameters not as in the files: " + "; ".join(problems))
        log.event(f"{len(expected)} parameters as in the files")
        for name, value in scn.run_params:
            set_checked(obs, name, value, ack_s)
            log.event(f"{name} = {value:g} for this run", kind="param", name=name, value=value)
        board, board_log, meta["board_command"] = start_board(scn, sitl.serial1_url,
                                                              out_dir / "board", fs)
        log.event("board started on SERIAL1")
        watch(obs, log, board, scn, kill_delay, fs, ack_s, deadline)
        meta["completed"] = True
    except (RunError, SitlError, TimeoutError, OSError) as e:  # ConnectionError: OSError
        meta["error"] = f"{type(e).__name__}: {e}"
        if log is not None:
            log.event("FAILED: " + meta["error"])
        else:
            print(f"[{run_name}] FAILED: {meta['error']}", flush=True)
    finally:
        if board is not None:
            stop_process(board)
            meta["board_exit"] = board.returncode
        if board_log is not None:
            board_log.close()
        if obs is not None:
            meta["bad_data"] = obs.bad_data
            obs.close()
        sitl.stop()
        if log is not None:
            meta["heartbeat_sources"] = log.heartbeat_sources
            log.close()
        (out_dir / "meta.json").write_text(json.dumps(meta, indent=2) + "\n")
    return meta["completed"]


def main(argv=None):
    fs = CONFIG.failsafe
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--scenarios", nargs="+", choices=list(SCENARIOS), default=list(SCENARIOS),
                    metavar="NAME", help="default, in this order: " + " ".join(SCENARIOS))
    ap.add_argument("--kills", type=int, default=fs.kills,
                    help=f"runs of 'kill' (default {fs.kills})")
    ap.add_argument("--seed", type=int,
                    help="seed of the kill moments (default: from the clock; kept in plan.json)")
    ap.add_argument("--out", type=Path, help="results directory (default results/<time>-failsafe)")
    ap.add_argument("--sitl-dir",
                    help=f"ArduPilot SITL directory (default {CONFIG.sitl.install_dir})")
    args = ap.parse_args(argv)
    if args.kills < 1:
        ap.error("--kills must be at least 1")
    stamp = dt.datetime.now().strftime("%Y%m%d-%H%M%S")
    out = args.out or SITL_DIR / "results" / f"{stamp}-failsafe"
    if out.exists() and any(out.iterdir()):
        ap.error(f"{out} is not empty, choose another --out")
    seed = args.seed if args.seed is not None else random.SystemRandom().randrange(1 << 31)
    try:
        expected = read_param_files(CONFIG.sitl.param_files)
        sitl_files = ensure_sitl(args.sitl_dir)
    except (OSError, ParmError, FetchError) as e:  # URLError is an OSError
        print(f"setup failed: {e}", file=sys.stderr)
        return 3
    runs = plan_runs(args.scenarios, args.kills, seed, fs.kill_window_s)
    out.mkdir(parents=True, exist_ok=True)
    (out / "plan.json").write_text(json.dumps(
        {"seed": seed, "runs": runs, "started_utc": dt.datetime.now(dt.UTC).isoformat()},
        indent=2) + "\n")
    ok = True
    for i, (run_name, scn_name, delay) in enumerate(runs, start=1):
        when = "" if delay is None else f", kill {delay:.2f} s after airborne"
        print(f"=== {i}/{len(runs)} {run_name}{when} -> {out / run_name}", flush=True)
        ok &= run_one(run_name, scn_name, delay, out / run_name, sitl_files, CONFIG, expected)
    code = failsafe_analyze.main([str(out)])
    return code if ok else 4


if __name__ == "__main__":
    sys.exit(main())
