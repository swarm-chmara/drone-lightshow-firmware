"""observer.py - what failsafe.py records on SERIAL0 during one stage 2 run.

Every row has the local time (s since the run started) and the vehicle time:
time_boot_ms where the message carries it, otherwise the estimate of the
observer's VehicleClock (empty before the first GLOBAL_POSITION_INT).

  positions.csv         GLOBAL_POSITION_INT: the autopilot's EKF estimate
  truth.csv             SIM_STATE: where the simulated copter really is
  states.csv            every change of flight mode, arming or landed state
  board_heartbeats.csv  the board's heartbeats, as forwarded by the autopilot
  targets.csv           POSITION_TARGET_LOCAL_NED: the target GUIDED flies to, metres
                        north/east/down of the EKF origin (sent in GUIDED only)
  sensors.csv           battery voltage (SYS_STATUS) and GPS fix (GPS_RAW_INT)
  events.jsonl          autopilot messages, injected failures, other events
"""

import csv
import json
import re
import time

from vehicle import MAV, mode_name

# SITL's message when the copter touches the ground (SIM_Aircraft.cpp,
# Copter-4.7.3); the speed is the vertical speed, positive down.
TOUCHDOWN = re.compile(r"SIM Hit ground at (-?[0-9.]+) m/s")


class FlightLog:
    def __init__(self, out_dir, vehicle, board_sysid):
        self.vehicle = vehicle  # its clock dates the messages without a timestamp
        self.board_sysid = board_sysid
        self.t_start = time.monotonic()
        self._files = []
        self.positions = self._writer(out_dir / "positions.csv", [
            "local_s", "time_boot_ms", "lat_e7", "lon_e7", "relative_alt_mm",
            "vx_cms", "vy_cms", "vz_cms"])
        self.truth = self._writer(out_dir / "truth.csv", [
            "local_s", "vehicle_ms", "lat_e7", "lon_e7", "alt_m", "vn", "ve", "vd"])
        self.states = self._writer(out_dir / "states.csv", [
            "local_s", "vehicle_ms", "mode", "armed", "landed_state"])
        self.board_heartbeats = self._writer(out_dir / "board_heartbeats.csv",
                                             ["local_s", "vehicle_ms"])
        self.targets = self._writer(out_dir / "targets.csv", [
            "local_s", "time_boot_ms", "north", "east", "down", "vn", "ve", "vd", "type_mask"])
        self.sensors = self._writer(out_dir / "sensors.csv", [
            "local_s", "vehicle_ms", "battery_v", "gps_fix", "satellites"])
        self._events = open(out_dir / "events.jsonl", "w")
        self._files.append(self._events)
        self.heartbeat_sources = {}  # "sysid/compid" -> count
        self.touchdowns = []  # local_s of every "SIM Hit ground"
        self._state = {"mode": None, "armed": None, "landed_state": None}

    def _writer(self, path, fields):
        f = open(path, "w", newline="")
        self._files.append(f)
        w = csv.writer(f)
        w.writerow(fields)
        return w

    def close(self):
        for f in self._files:
            f.close()

    def _times(self, local_s):
        clock = self.vehicle.clock
        vehicle_ms = round(clock.now_ms(local_s)) if clock.synced else ""
        return [f"{local_s - self.t_start:.3f}", vehicle_ms]

    def event(self, text, local_s=None, **fields):
        local_s = time.monotonic() if local_s is None else local_s
        rel_s, vehicle_ms = self._times(local_s)
        entry = {"local_s": float(rel_s), "vehicle_ms": vehicle_ms or None, "text": text,
                 **fields}
        self._events.write(json.dumps(entry) + "\n")
        self._events.flush()
        print(f"[observer {float(rel_s):7.2f}s] {text}", flush=True)

    def _set_state(self, local_s, **changes):
        if all(self._state[k] == v for k, v in changes.items()):
            return
        old = dict(self._state)
        self._state.update(changes)
        s = self._state
        self.states.writerow(self._times(local_s) + [s["mode"], s["armed"], s["landed_state"]])
        if (old["mode"], old["armed"]) != (s["mode"], s["armed"]):
            self.event(f"mode {mode_name(s['mode'])}, {'armed' if s['armed'] else 'disarmed'}",
                       local_s, kind="state", mode=s["mode"], armed=s["armed"])

    def message(self, msg, local_s):
        """Vehicle.on_message: called for every valid message, before Vehicle uses it."""
        kind = msg.get_type()
        if kind == "GLOBAL_POSITION_INT":
            self.positions.writerow([f"{local_s - self.t_start:.3f}", msg.time_boot_ms, msg.lat,
                                     msg.lon, msg.relative_alt, msg.vx, msg.vy, msg.vz])
        elif kind == "SIM_STATE":
            self.truth.writerow(self._times(local_s) + [
                msg.lat_int, msg.lon_int, f"{msg.alt:.3f}", f"{msg.vn:.3f}", f"{msg.ve:.3f}",
                f"{msg.vd:.3f}"])
        elif kind == "HEARTBEAT":
            src = f"{msg.get_srcSystem()}/{msg.get_srcComponent()}"
            self.heartbeat_sources[src] = self.heartbeat_sources.get(src, 0) + 1
            if msg.get_srcSystem() == self.board_sysid:
                self.board_heartbeats.writerow(self._times(local_s))
            elif msg.autopilot == MAV.MAV_AUTOPILOT_ARDUPILOTMEGA:
                armed = bool(msg.base_mode & MAV.MAV_MODE_FLAG_SAFETY_ARMED)
                self._set_state(local_s, mode=msg.custom_mode, armed=armed)
        elif kind == "EXTENDED_SYS_STATE":
            self._set_state(local_s, landed_state=msg.landed_state)
        elif kind == "POSITION_TARGET_LOCAL_NED":
            self.targets.writerow([f"{local_s - self.t_start:.3f}", msg.time_boot_ms,
                                   *(f"{x:.3f}" for x in (msg.x, msg.y, msg.z, msg.vx, msg.vy,
                                                          msg.vz)), msg.type_mask])
        elif kind == "SYS_STATUS":
            self.sensors.writerow(self._times(local_s) + [msg.voltage_battery / 1000, "", ""])
        elif kind == "GPS_RAW_INT":
            self.sensors.writerow(self._times(local_s) + ["", msg.fix_type,
                                                          msg.satellites_visible])
        elif kind == "STATUSTEXT":
            touchdown = TOUCHDOWN.match(msg.text)
            if touchdown:
                self.touchdowns.append(local_s)
                self.event("FC: " + msg.text, local_s, kind="touchdown",
                           speed_mps=float(touchdown.group(1)))
            else:
                self.event("FC: " + msg.text, local_s, kind="statustext")
