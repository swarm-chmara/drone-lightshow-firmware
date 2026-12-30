#!/usr/bin/env python3
"""board.py - stage 2: our drone board, played by a script, on a running SITL.

Does what the ESP32 board will do in stage 4: connects as sysid 245 / compid
191, sends a heartbeat every second from the loop that streams the setpoints,
then GUIDED, arming, takeoff to 10 m, the stage 1 trajectory and LAND.
failsafe.py starts it on SERIAL1 of a SITL whose SERIAL0 it watches, and may
kill it (stage 2 a). With --fault the board misbehaves itself, from
trajectory time --fault-at on:

  stop      no more setpoints, the heartbeat continues; after --observe
            seconds the board commands LAND (stage 2 b)
  runaway   the targets leave the circle on a straight line at the current
            speed, for --observe seconds or until a failsafe (stage 2 e)
  disarm    motors stopped in flight: ARM_DISARM with param2 21196 (stage 2 f)

When the autopilot switches mode by itself (a failsafe), the board stops
streaming, keeps the heartbeat and waits for the disarm. Events go to
events.jsonl as they happen, so a killed board still leaves its timeline.

Usage:
  board.py --connect URL --out DIR [--variant pos|posvel]
           [--fault stop|runaway|disarm] [--fault-at S] [--observe S]
Exit code: 0 the flight ended with the vehicle disarmed, 2 wrong arguments,
4 the flight failed (reason in meta.json).
"""

import argparse
import datetime as dt
import json
import sys
from dataclasses import asdict
from pathlib import Path

from config import CONFIG, VARIANTS
from fly import FAULTS, Fault, FlightError, Recorder, land, prepare, stream, wait_disarmed
from vehicle import Vehicle


def run(url, variant, out_dir, fault, cfg):
    f = cfg.flight
    rec = Recorder(out_dir, "board", live_events=True)
    meta = {"role": "board", "variant": variant, "type_mask": VARIANTS[variant],
            "connect": url, "fault": asdict(fault) if fault else None,
            "ardupilot_tag": cfg.ardupilot.tag, "trajectory": asdict(cfg.trajectory),
            "flight": asdict(f), "started_utc": dt.datetime.now(dt.UTC).isoformat(),
            "completed": False, "error": None}
    vehicle = None
    try:
        vehicle = Vehicle(url, f.sysid, f.compid, out_dir / "board.tlog", f.heartbeat_period_s)
        rec.vehicle = vehicle
        vehicle.on_position = rec.position
        vehicle.on_event = rec.event
        vehicle.wait_heartbeat(f.connect_timeout_s)
        frame = prepare(vehicle, rec, cfg, meta)
        ended = stream(vehicle, rec, VARIANTS[variant], cfg, frame, meta, fault,
                       allow_failsafe=True)
        meta["stream_ended"] = ended
        if ended in ("done", "stop", "runaway"):
            land(vehicle, rec, cfg)  # nothing ended the flight: the board lands itself
        else:
            wait_disarmed(vehicle, rec, cfg)  # a failsafe or the forced disarm
        meta["completed"] = True
    except (FlightError, TimeoutError, OSError) as e:  # ConnectionError is an OSError
        meta["error"] = f"{type(e).__name__}: {e}"
        rec.event("FAILED: " + meta["error"])
    finally:
        if vehicle is not None:
            meta["bad_data"] = vehicle.bad_data
            vehicle.close()
        rec.close()
        meta["events"] = rec.events
        (out_dir / "meta.json").write_text(json.dumps(meta, indent=2) + "\n")
    return meta["completed"]


def main(argv=None):
    fs, traj = CONFIG.failsafe, CONFIG.trajectory
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--connect", required=True,
                    help="MAVLink URL of the autopilot, e.g. tcp:127.0.0.1:5762 (SERIAL1)")
    ap.add_argument("--out", type=Path, required=True, help="directory for the board's files")
    ap.add_argument("--variant", choices=list(VARIANTS), default="posvel")
    ap.add_argument("--fault", choices=FAULTS)
    ap.add_argument("--fault-at", type=float, default=fs.fault_at_s,
                    help=f"trajectory time of the fault [s] (default {fs.fault_at_s:g})")
    ap.add_argument("--observe", type=float, default=fs.observe_s,
                    help=f"how long stop/runaway last [s] (default {fs.observe_s:g})")
    args = ap.parse_args(argv)
    if not 0.0 <= args.fault_at <= traj.duration_s:
        ap.error(f"--fault-at must be within the trajectory, 0..{traj.duration_s:g} s")
    if args.observe <= 0.0:
        ap.error("--observe must be positive")
    fault = Fault(args.fault, args.fault_at, args.observe) if args.fault else None
    args.out.mkdir(parents=True, exist_ok=True)
    return 0 if run(args.connect, args.variant, args.out, fault, CONFIG) else 4


if __name__ == "__main__":
    sys.exit(main())
