"""MAVLink link to one ArduCopter: commands with ACK, streams and vehicle time.

Everything runs in one thread. The caller drives the link with pump(), which
reads messages, keeps the vehicle state and sends our heartbeat when due, so
the heartbeat stops whenever the loop that streams setpoints stops. A passive
link (heartbeat_period_s=None) never sends a heartbeat: an observer that must
not look like a ground station to the GCS failsafe.
"""

import math
import os
import time
from collections import deque

os.environ.setdefault("MAVLINK20", "1")  # before pymavlink is imported
from pymavlink import mavutil  # noqa: E402

MAV = mavutil.mavlink


def mode_name(mode):
    """ArduCopter flight mode number -> name (GUIDED, LAND, ...)."""
    return mavutil.mode_mapping_acm.get(mode, str(mode))


class VehicleClock:
    """Vehicle time (time_boot_ms) estimated from the local monotonic clock.

    Each message stamped by the vehicle gives vehicle_time - local_time, i.e.
    the clock offset minus the transport delay. The largest value over a short
    window is the best estimate and still follows a slow drift of SITL time.
    """

    def __init__(self, window_s=2.0):
        self.window_s = window_s
        self._samples = deque()  # (local_s, offset_s)

    def observe(self, vehicle_ms, local_s):
        self._samples.append((local_s, vehicle_ms / 1000.0 - local_s))
        while self._samples and self._samples[0][0] < local_s - self.window_s:
            self._samples.popleft()

    @property
    def synced(self):
        return bool(self._samples)

    def now_ms(self, local_s=None):
        if not self._samples:
            raise RuntimeError("no time-stamped message received yet")
        local_s = time.monotonic() if local_s is None else local_s
        return (local_s + max(o for _, o in self._samples)) * 1000.0


class Vehicle:
    def __init__(self, url, sysid, compid, tlog_path=None, heartbeat_period_s=1.0):
        self.conn = mavutil.mavlink_connection(
            url, source_system=sysid, source_component=compid, retries=20, reconnect_delay=0.5
        )
        if tlog_path:
            self.conn.setup_logfile(str(tlog_path))
        # pymavlink only prints a message when the peer closes the socket;
        # stop the flight instead of spinning on a dead link.
        self.conn.handle_eof = self.conn.handle_disconnect = self._disconnected
        self.target = (0, 0)
        self.clock = VehicleClock()
        self.heartbeat_period_s = heartbeat_period_s  # None: never send a heartbeat
        self._next_heartbeat = 0.0 if heartbeat_period_s else math.inf
        self.mode = None
        self.armed = False
        self.system_status = None  # MAV_STATE of the autopilot
        self.position = None  # last GLOBAL_POSITION_INT
        self.home = None  # last HOME_POSITION
        self.version = None  # AUTOPILOT_VERSION
        self.acks = {}  # command id -> last COMMAND_ACK result
        self.params = {}  # name -> value of the last PARAM_VALUE
        self.bad_data = 0
        self.on_message = None  # callback(msg, local_s): every valid message received
        self.on_position = None  # callback(msg, local_s)
        self.on_event = None  # callback(text, local_s): STATUSTEXT and state changes
        self.liveness = None  # callable that raises when the vehicle is gone
        self._next_liveness = 0.0

    def close(self):
        self.conn.close()

    @staticmethod
    def _disconnected():
        raise ConnectionError("the vehicle closed the MAVLink connection")

    # --- receive -----------------------------------------------------------
    def pump(self, duration_s):
        """Handles messages and heartbeats for duration_s seconds."""
        end = time.monotonic() + duration_s
        while True:
            now = time.monotonic()
            if now >= self._next_heartbeat:
                self.conn.mav.heartbeat_send(
                    MAV.MAV_TYPE_ONBOARD_CONTROLLER, MAV.MAV_AUTOPILOT_INVALID, 0, 0,
                    MAV.MAV_STATE_ACTIVE)
                self._next_heartbeat = now + self.heartbeat_period_s
            if self.liveness and now >= self._next_liveness:
                self.liveness()  # raises when the simulator is gone
                self._next_liveness = now + 0.2
            msg = self.conn.recv_msg()
            if msg is not None:
                self._handle(msg, time.monotonic())
            elif now >= end:
                return
            else:
                self.conn.select(min(end, self._next_heartbeat) - now)

    def wait(self, predicate, timeout_s, what):
        end = time.monotonic() + timeout_s
        while not predicate():
            if time.monotonic() > end:
                raise TimeoutError(f"timeout ({timeout_s:.0f} s) waiting for {what}")
            self.pump(0.05)

    def _handle(self, msg, local_s):
        kind = msg.get_type()
        if kind == "BAD_DATA":
            self.bad_data += 1
            return
        if self.on_message:
            self.on_message(msg, local_s)
        if msg.get_srcSystem() == self.conn.source_system:
            return
        if kind == "HEARTBEAT":
            if msg.autopilot == MAV.MAV_AUTOPILOT_ARDUPILOTMEGA and msg.type != MAV.MAV_TYPE_GCS:
                self.target = (msg.get_srcSystem(), msg.get_srcComponent())
                state = (msg.custom_mode, bool(msg.base_mode & MAV.MAV_MODE_FLAG_SAFETY_ARMED))
                if state != (self.mode, self.armed) and self.on_event:
                    name = mode_name(state[0])
                    self.on_event(f"mode {name}, {'armed' if state[1] else 'disarmed'}", local_s)
                self.mode, self.armed = state
                self.system_status = msg.system_status
        elif kind == "GLOBAL_POSITION_INT":
            self.clock.observe(msg.time_boot_ms, local_s)
            self.position = msg
            if self.on_position:
                self.on_position(msg, local_s)
        elif kind == "COMMAND_ACK":
            self.acks[msg.command] = msg.result
        elif kind == "HOME_POSITION":
            self.home = msg
        elif kind == "AUTOPILOT_VERSION":
            self.version = msg
        elif kind == "PARAM_VALUE":
            self.params[msg.param_id] = msg.param_value
        elif kind == "STATUSTEXT" and self.on_event:
            self.on_event("FC: " + msg.text, local_s)

    # --- commands ----------------------------------------------------------
    def wait_heartbeat(self, timeout_s):
        self.wait(lambda: self.target != (0, 0), timeout_s, "vehicle heartbeat")

    def command(self, command, params, timeout_s):
        """Sends COMMAND_LONG and returns the MAV_RESULT, or None on timeout."""
        self.acks.pop(command, None)
        p = list(params) + [0.0] * (7 - len(params))
        self.conn.mav.command_long_send(*self.target, command, 0, *p)
        try:
            self.wait(lambda: command in self.acks, timeout_s, f"COMMAND_ACK {command}")
        except TimeoutError:
            return None
        return self.acks[command]

    def request_message(self, msg_id, timeout_s):
        return self.command(MAV.MAV_CMD_REQUEST_MESSAGE, [msg_id], timeout_s)

    def set_message_rate(self, msg_id, rate_hz, timeout_s):
        interval_us = 1e6 / rate_hz
        return self.command(MAV.MAV_CMD_SET_MESSAGE_INTERVAL, [msg_id, interval_us], timeout_s)

    def set_mode(self, mode, timeout_s):
        return self.command(
            MAV.MAV_CMD_DO_SET_MODE, [MAV.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode], timeout_s)

    def arm(self, timeout_s):
        return self.command(MAV.MAV_CMD_COMPONENT_ARM_DISARM, [1], timeout_s)

    def force_disarm(self, timeout_s):
        """Stops the motors even in flight: param2 21196 skips the disarm checks
        (GCS_MAVLINK::handle_command_component_arm_disarm, Copter-4.7.3)."""
        return self.command(MAV.MAV_CMD_COMPONENT_ARM_DISARM, [0, 21196], timeout_s)

    def takeoff(self, alt_m, timeout_s):
        return self.command(MAV.MAV_CMD_NAV_TAKEOFF, [0, 0, 0, 0, 0, 0, alt_m], timeout_s)

    def _param_reply(self, name, timeout_s):
        try:
            self.wait(lambda: name in self.params, timeout_s, f"PARAM_VALUE {name}")
        except TimeoutError:
            return None
        return self.params[name]

    def get_param(self, name, timeout_s):
        """Returns the value, or None when the vehicle does not answer (unknown name)."""
        self.params.pop(name, None)
        self.conn.mav.param_request_read_send(*self.target, name.encode(), -1)
        return self._param_reply(name, timeout_s)

    def set_param(self, name, value, timeout_s):
        """Returns the value the vehicle reports after the change, or None."""
        self.params.pop(name, None)
        self.conn.mav.param_set_send(*self.target, name.encode(), float(value),
                                     MAV.MAV_PARAM_TYPE_REAL32)
        return self._param_reply(name, timeout_s)

    def send_position_target(self, time_boot_ms, frame, type_mask, lat_e7, lon_e7, alt_m, vel_ned):
        self.conn.mav.set_position_target_global_int_send(
            int(time_boot_ms) & 0xFFFFFFFF, *self.target, frame, type_mask,
            lat_e7, lon_e7, alt_m, *vel_ned, 0.0, 0.0, 0.0, 0.0, 0.0)
