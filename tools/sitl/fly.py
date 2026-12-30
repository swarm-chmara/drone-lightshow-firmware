#!/usr/bin/env python3
"""fly.py - stage 1: fly the reference trajectory in ArduCopter SITL, measure the error.

For each variant a fresh SITL (no MAVProxy) is started and the script:
GUIDED, arm, takeoff to 10 m, hover, then one SET_POSITION_TARGET_GLOBAL_INT
every 100 ms of vehicle time along the 60 s trajectory, hold of the last
point, LAND, wait for disarm. Every GLOBAL_POSITION_INT (50 Hz) is stored;
analyze.py then computes the 3D error at each time_boot_ms.

Variants: pos (type_mask 3576, position only), posvel (3520, position and
velocity). SITL loads the flight controller's parameter file and the SITL
overrides (config.SitlSettings.param_files); every value is read back from the
autopilot before arming. Normally started through run.sh, which prepares the venv.

Usage:
  fly.py [--variants pos posvel] [--out DIR] [--sitl-dir DIR]
         [--sitl-binary FILE --sitl-defaults FILE]
Exit code: 0 criterion met, 1 criterion not met, 2 wrong arguments,
3 the SITL download or a parameter file failed, 4 a flight failed.
"""

import argparse
import contextlib
import csv
import datetime as dt
import json
import sys
import time
from dataclasses import asdict, dataclass
from pathlib import Path

import analyze
from config import (CONFIG, COPTER_MODE_GUIDED, COPTER_MODE_LAND, FRAME_GLOBAL_RELATIVE_ALT,
                    SITL_DIR, VARIANTS)
from fetch_sitl import FetchError, ensure_sitl
from geo import LocalFrame
from parm import ParmError, check_params, merge, read_parm
from sitl import Sitl, SitlError
from trajectory import Runaway
from vehicle import MAV, Vehicle, mode_name

POSITION_FIELDS = ["time_boot_ms", "local_s", "lat_e7", "lon_e7", "relative_alt_mm",
                   "vx_cms", "vy_cms", "vz_cms"]
SETPOINT_FIELDS = ["k", "t_s", "due_ms", "sent_ms", "lat_e7", "lon_e7", "alt_m",
                   "vn", "ve", "vd", "e", "n", "u"]


class FlightError(RuntimeError):
    pass


# Stage 2: ways the board misbehaves on purpose (board.py --fault).
FAULTS = ("stop", "runaway", "disarm")


@dataclass(frozen=True)
class Fault:
    """From trajectory time at_s on: "stop" sends no more setpoints but keeps the
    heartbeat, "runaway" leaves the circle on a straight line, "disarm" stops the
    motors in flight. The stream then ends at at_s + observe_s."""

    kind: str
    at_s: float
    observe_s: float


class Recorder:
    """Writes one flight to CSV while it happens and collects events for meta.json.

    live_events: also append every event to events.jsonl at once, so that a
    process killed with SIGKILL (stage 2 a) still leaves its timeline behind.
    """

    def __init__(self, out_dir, label, live_events=False):
        self.label = label
        self.t_start = time.monotonic()
        self._files = []
        self.positions = self._writer(out_dir / "positions.csv", POSITION_FIELDS)
        self.setpoints = self._writer(out_dir / "setpoints.csv", SETPOINT_FIELDS)
        self.events = []
        self.vehicle = None
        self._live = open(out_dir / "events.jsonl", "w") if live_events else None
        if self._live:
            self._files.append(self._live)

    def _writer(self, path, fields):
        f = open(path, "w", newline="")
        self._files.append(f)
        w = csv.writer(f)
        w.writerow(fields)
        return w

    def close(self):
        for f in self._files:
            f.close()

    def position(self, m, local_s):
        self.positions.writerow([m.time_boot_ms, f"{local_s - self.t_start:.4f}", m.lat, m.lon,
                                 m.relative_alt, m.vx, m.vy, m.vz])

    def event(self, text, local_s=None, **fields):
        """fields: machine-readable details, e.g. kind="t0" (read by the analysis)."""
        local_s = time.monotonic() if local_s is None else local_s
        clock = self.vehicle.clock if self.vehicle else None
        vehicle_ms = round(clock.now_ms(local_s)) if clock and clock.synced else None
        entry = {"local_s": round(local_s - self.t_start, 3), "vehicle_ms": vehicle_ms,
                 "text": text, **fields}
        self.events.append(entry)
        if self._live:
            self._live.write(json.dumps(entry) + "\n")
            self._live.flush()
        print(f"[{self.label} {local_s - self.t_start:7.2f}s] {text}", flush=True)


def achieve(vehicle, attempt, done, what, timeout_s, retry_s):
    """Repeats attempt() until done() holds; the vehicle may refuse until ready."""
    end = time.monotonic() + timeout_s
    while not done():
        if time.monotonic() > end:
            raise FlightError(f"{what}: not reached within {timeout_s:.0f} s")
        attempt()
        with contextlib.suppress(TimeoutError):
            vehicle.wait(done, retry_s, what)


def check_version(vehicle, pin, timeout_s):
    vehicle.request_message(MAV.MAVLINK_MSG_ID_AUTOPILOT_VERSION, timeout_s)
    vehicle.wait(lambda: vehicle.version is not None, timeout_s, "AUTOPILOT_VERSION")
    v = vehicle.version.flight_sw_version
    got = ((v >> 24) & 0xFF, (v >> 16) & 0xFF, (v >> 8) & 0xFF, v & 0xFF)
    custom = bytes(vehicle.version.flight_custom_version).rstrip(b"\0").decode("ascii", "replace")
    if got != pin.version or custom != pin.custom_version:
        raise FlightError(
            f"SITL reports {got} {custom}, expected {pin.version} {pin.custom_version}")
    return f"{got[0]}.{got[1]}.{got[2]} ({custom})"


def read_param_files(paths):
    """The values SITL must end up with: the files merged, later files winning."""
    return merge(*(read_parm(p) for p in paths))


def check_vehicle_params(vehicle, expected, timeout_s):
    problems = check_params(expected, lambda name: vehicle.get_param(name, timeout_s))
    if problems:
        raise FlightError("parameters not as in the files: " + "; ".join(problems))


def prepare(vehicle, rec, cfg, meta, expected_params=None):
    """Checks, GUIDED, arming, takeoff and hover; returns the east/north frame at home.

    expected_params None: someone else has checked the parameters (failsafe.py).
    """
    f, traj = cfg.flight, cfg.trajectory
    ack_s = f.command_ack_timeout_s
    meta["reported_version"] = check_version(vehicle, cfg.ardupilot, ack_s)
    rec.event(f"ArduCopter {meta['reported_version']}")
    if expected_params is not None:
        check_vehicle_params(vehicle, expected_params, ack_s)
        rec.event(f"{len(expected_params)} parameters as in the files")
    if vehicle.set_message_rate(MAV.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, f.position_rate_hz,
                                ack_s) != MAV.MAV_RESULT_ACCEPTED:
        raise FlightError("GLOBAL_POSITION_INT stream refused")

    # The autopilot selects its initial mode (STABILIZE) when it leaves
    # MAV_STATE_BOOT and so replaces a GUIDED accepted earlier: seen in every
    # run. Wait for the end of the boot, and still check mode and arming state
    # together (same HEARTBEAT), so that arming in a wrong mode is never missed.
    booting = (None, MAV.MAV_STATE_UNINIT, MAV.MAV_STATE_BOOT)
    vehicle.wait(lambda: vehicle.system_status not in booting, f.ready_timeout_s,
                 "end of the autopilot boot")

    def guided_then_arm():
        if vehicle.mode != COPTER_MODE_GUIDED:
            vehicle.set_mode(COPTER_MODE_GUIDED, ack_s)
        elif not vehicle.armed:
            vehicle.arm(ack_s)

    achieve(vehicle, guided_then_arm,
            lambda: vehicle.mode == COPTER_MODE_GUIDED and vehicle.armed,
            "GUIDED and armed", f.ready_timeout_s, f.retry_period_s)
    rec.event("armed in GUIDED")
    if vehicle.takeoff(f.takeoff_alt_m, ack_s) != MAV.MAV_RESULT_ACCEPTED:
        raise FlightError("takeoff refused")
    vehicle.wait(lambda: vehicle.position is not None and
                 vehicle.position.relative_alt / 1000 >= f.takeoff_alt_m - f.takeoff_tolerance_m,
                 f.takeoff_timeout_s, "takeoff altitude")
    rec.event("takeoff altitude reached")
    vehicle.pump(f.settle_s)

    vehicle.home = None
    vehicle.request_message(MAV.MAVLINK_MSG_ID_HOME_POSITION, ack_s)
    vehicle.wait(lambda: vehicle.home is not None, ack_s, "HOME_POSITION")
    home = vehicle.home
    frame = LocalFrame(home.latitude, home.longitude)
    meta["home"] = {"lat_e7": home.latitude, "lon_e7": home.longitude, "alt_mm": home.altitude}
    p = vehicle.position  # where the hover really is, relative to the first point
    east, north = frame.to_en(p.lat, p.lon)
    up = p.relative_alt / 1000 - traj.alt_base_m
    meta["start_offset_m"] = [round(east, 3), round(north, 3), round(up, 3)]
    return frame


def stream(vehicle, rec, type_mask, cfg, frame, meta, fault=None, allow_failsafe=False):
    """Streams the setpoints on the vehicle clock and returns why the stream ended.

    Without a fault: the trajectory, then the hold of the last point ("done").
    With a fault: until fault.at_s + fault.observe_s (returns the fault kind),
    or at once for "disarm". If the autopilot leaves GUIDED by itself (a
    failsafe), returns "left GUIDED" when allow_failsafe, otherwise fails.
    """
    f, traj = cfg.flight, cfg.trajectory
    # Setpoint k is sent when the vehicle clock reaches t0 + k * period; after
    # the last point the final position is held (sample() clamps the time).
    period = f.setpoint_period_s
    if fault is None:
        count = len(traj.setpoint_times(period)) + round(f.hold_s / period)
    else:
        count = round((fault.at_s + fault.observe_s) / period) + 1
    reference, sending, last_sent_ms = traj, True, None
    t0_ms = vehicle.clock.now_ms() + f.start_lead_s * 1000
    meta["t0_ms"] = t0_ms
    meta["end_ms"] = t0_ms + (traj.duration_s + f.hold_s) * 1000
    rec.event(f"trajectory start, t0 = {t0_ms:.0f} ms vehicle time", kind="t0", t0_ms=t0_ms)
    for k in range(count):
        t = k * period
        due_ms = t0_ms + t * 1000
        while (now_ms := vehicle.clock.now_ms()) < due_ms:
            vehicle.pump((due_ms - now_ms) / 1000)
        if vehicle.mode != COPTER_MODE_GUIDED:
            if not allow_failsafe:
                raise FlightError(f"left GUIDED (mode {vehicle.mode}) at t = {t:.1f} s")
            rec.event(f"autopilot switched to {mode_name(vehicle.mode)} at t = {t:.1f} s, "
                      "stream stopped", kind="left_guided", t_s=t)
            return "left GUIDED"
        if fault and t >= fault.at_s - 1e-9:
            if fault.kind == "disarm":
                sent_s = time.monotonic()
                result = vehicle.force_disarm(f.command_ack_timeout_s)
                rec.event(f"forced disarm at t = {t:.1f} s (COMMAND_ACK {result})", sent_s,
                          kind="fault", fault="disarm", t_s=t)
                return "disarm"
            if fault.kind == "stop" and sending:
                sending = False
                rec.event(f"setpoints stopped at t = {t:.1f} s, heartbeat continues",
                          kind="fault", fault="stop", t_s=t, last_sent_ms=last_sent_ms)
            if fault.kind == "runaway" and reference is traj:
                reference = Runaway(traj.sample(fault.at_s), fault.at_s)
                rec.event(f"targets leave the circle on a straight line at t = {t:.1f} s",
                          kind="fault", fault="runaway", t_s=t)
        if not sending:
            continue
        st = reference.sample(t)
        lat, lon = frame.to_latlon_e7(st.pos.e, st.pos.n)
        vel_ned = (st.vel.n, st.vel.e, -st.vel.u)
        vehicle.send_position_target(now_ms, FRAME_GLOBAL_RELATIVE_ALT, type_mask, lat, lon,
                                     st.pos.u, vel_ned)
        last_sent_ms = now_ms
        rec.setpoints.writerow([k, f"{t:.3f}", f"{due_ms:.1f}", f"{now_ms:.1f}", lat, lon,
                                f"{st.pos.u:.4f}", *(f"{x:.4f}" for x in vel_ned),
                                *(f"{x:.4f}" for x in st.pos)])
    if fault is None:
        rec.event("trajectory and hold done")
        return "done"
    rec.event(f"{fault.observe_s:g} s watched after the fault")
    return fault.kind


def wait_disarmed(vehicle, rec, cfg):
    vehicle.wait(lambda: not vehicle.armed, cfg.flight.land_timeout_s, "landing and disarm")
    rec.event("disarmed", kind="disarmed")


def land(vehicle, rec, cfg):
    f = cfg.flight
    # logged before the command: stage 2 tells the board's LAND from a failsafe by its time
    rec.event("commanding LAND", kind="land")
    achieve(vehicle, lambda: vehicle.set_mode(COPTER_MODE_LAND, f.command_ack_timeout_s),
            lambda: vehicle.mode == COPTER_MODE_LAND, "LAND", f.ready_timeout_s, f.retry_period_s)
    rec.event("LAND")
    wait_disarmed(vehicle, rec, cfg)


def fly(vehicle, rec, type_mask, cfg, meta, expected_params):
    """Stage 1: the whole flight."""
    frame = prepare(vehicle, rec, cfg, meta, expected_params)
    stream(vehicle, rec, type_mask, cfg, frame, meta)
    land(vehicle, rec, cfg)


def fly_variant(variant, binary, defaults, out_dir, cfg, expected_params):
    out_dir.mkdir(parents=True, exist_ok=False)
    type_mask = VARIANTS[variant]
    f = cfg.flight
    sitl = Sitl(binary, [defaults, *cfg.sitl.param_files], out_dir / "sitl", cfg.sitl)
    rec = Recorder(out_dir, variant)
    meta = {"variant": variant, "type_mask": type_mask,
            "coordinate_frame": FRAME_GLOBAL_RELATIVE_ALT,
            "ardupilot_tag": cfg.ardupilot.tag, "ardupilot_commit": cfg.ardupilot.commit,
            "sitl_command": sitl.command, "trajectory": asdict(cfg.trajectory),
            "flight": asdict(f), "params": expected_params,
            "started_utc": dt.datetime.now(dt.UTC).isoformat(),
            "completed": False, "error": None}
    vehicle = None
    try:
        sitl.start()
        rec.event("SITL started: " + " ".join(sitl.command))
        vehicle = Vehicle(sitl.url, f.sysid, f.compid, out_dir / "flight.tlog",
                          f.heartbeat_period_s)
        rec.vehicle = vehicle
        vehicle.liveness = sitl.check_alive
        vehicle.on_position = rec.position
        vehicle.on_event = rec.event
        vehicle.wait_heartbeat(f.connect_timeout_s)
        fly(vehicle, rec, type_mask, cfg, meta, expected_params)
        meta["completed"] = True
    except (FlightError, SitlError, TimeoutError, OSError) as e:
        meta["error"] = f"{type(e).__name__}: {e}"
        rec.event("FAILED: " + meta["error"])
    finally:
        if vehicle is not None:
            meta["bad_data"] = vehicle.bad_data
            vehicle.close()
        sitl.stop()
        rec.close()
        meta["events"] = rec.events
        (out_dir / "meta.json").write_text(json.dumps(meta, indent=2) + "\n")
    return meta["completed"]


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--variants", nargs="+", choices=list(VARIANTS), default=list(VARIANTS))
    ap.add_argument("--out", type=Path, help="results directory (default results/<time>)")
    ap.add_argument("--sitl-dir",
                    help=f"ArduPilot SITL directory (default {CONFIG.sitl.install_dir})")
    ap.add_argument("--sitl-binary", type=Path,
                    help="own build of arducopter instead of the pinned download; the "
                    "version check still requires the pinned release")
    ap.add_argument("--sitl-defaults", type=Path,
                    help="defaults for --sitl-binary (Tools/autotest/default_params/copter.parm)")
    args = ap.parse_args(argv)
    if bool(args.sitl_binary) != bool(args.sitl_defaults):
        ap.error("--sitl-binary and --sitl-defaults go together")
    out = args.out or SITL_DIR / "results" / dt.datetime.now().strftime("%Y%m%d-%H%M%S")
    if any((out / v).exists() for v in args.variants):
        ap.error(f"{out} already holds results of these variants, choose another --out")
    try:
        expected_params = read_param_files(CONFIG.sitl.param_files)
    except (OSError, ParmError) as e:
        print(f"cannot read the parameter files: {e}", file=sys.stderr)
        return 3
    if args.sitl_binary:
        binary, defaults = args.sitl_binary.resolve(), args.sitl_defaults.resolve()
    else:
        try:
            binary, defaults = ensure_sitl(args.sitl_dir)
        except (OSError, FetchError) as e:  # URLError is an OSError
            print(f"cannot prepare SITL: {e}", file=sys.stderr)
            return 3
    ok = True
    for variant in args.variants:
        print(f"=== {variant}: type_mask {VARIANTS[variant]} -> {out / variant}", flush=True)
        ok &= fly_variant(variant, binary, defaults, out / variant, CONFIG, expected_params)
    code = analyze.main([str(out)])
    return code if ok else 4


if __name__ == "__main__":
    sys.exit(main())
