"""Settings for tools/sitl: pinned ArduPilot build, SITL launch and thresholds.

All values live here so that a run can be reproduced and every threshold is
reviewed in one place. Values taken from a document cite it; values decided
in review give the date; values chosen without a source are marked ASSUMPTION
and may change after review.
"""

from dataclasses import dataclass, field
from pathlib import Path

from trajectory import CircleTrajectory

# MAVLink constants used by the scripts (common.xml shipped with pymavlink 2.4.50).
# POSITION_TARGET_TYPEMASK: bit set = field ignored. 3576 = ignore velocity,
# acceleration, yaw and yaw rate; 3520 = the same but velocity is used. Both
# values are listed in https://ardupilot.org/dev/docs/copter-commands-in-guided-mode.html
TYPE_MASK_POS = 3576
TYPE_MASK_POS_VEL = 3520
# MAV_FRAME_GLOBAL_RELATIVE_ALT (3): altitude relative to home. common.xml marks
# the *_INT synonym (6) as superseded; ArduPilot 4.7.3 accepts both
# (GCS_MAVLINK::mavlink_coordinate_frame_to_location_alt_frame).
FRAME_GLOBAL_RELATIVE_ALT = 3
# ArduCopter flight mode numbers (ArduCopter/mode.h, Mode::Number, Copter-4.7.3).
COPTER_MODE_GUIDED = 4
COPTER_MODE_LAND = 9

VARIANTS = {
    "pos": TYPE_MASK_POS,
    "posvel": TYPE_MASK_POS_VEL,
}

SITL_DIR = Path(__file__).resolve().parent
REPO_ROOT = SITL_DIR.parents[1]
# Parameters for the flight controller, and what SITL changes on top of them.
CONTROLLER_PARM = REPO_ROOT / "config" / "ardupilot" / "chmara-copter.parm"
SITL_OVERRIDES_PARM = SITL_DIR / "sitl-overrides.parm"
# Cells of our pack (LiPo 4S 650 mAh, project assumption) and of SITL's default
# "+" frame (SIM_Frame.h, Copter-4.7.3: maxVoltage 4.2 * 3).
PACK_CELLS = 4
SITL_PACK_CELLS = 3


@dataclass(frozen=True)
class ArduPilotPin:
    """The ArduCopter release used in SITL and, later, on the flight controller."""

    # Latest Copter stable of the 4.7 line on 2026-12-29 (4.7.4 is still beta1).
    tag: str = "Copter-4.7.3"
    commit: str = "d9c5097c3d8333435712ffed86bca8ce00c4bb46"
    # AUTOPILOT_VERSION.flight_sw_version: major, minor, patch, type (255 = official).
    version: tuple = (4, 7, 3, 255)
    binary_url: str = (
        "https://firmware.ardupilot.org/Copter/stable-4.7.3/SITL_x86_64_linux_gnu/arducopter"
    )
    # SHA-256 of the files downloaded on 2026-12-29 (trust on first use: the
    # firmware server publishes no checksums, git-version.txt names the commit).
    binary_sha256: str = "37e8502e9dd7ed19f4e825c37e2992f4128d41f1cc92837c1dc07a172b62cb1e"
    # Default parameters that sim_vehicle.py loads for frame "quad"
    # (Tools/autotest/pysim/vehicleinfo.py at the same tag).
    defaults_url: str = (
        "https://raw.githubusercontent.com/ArduPilot/ardupilot/Copter-4.7.3/"
        "Tools/autotest/default_params/copter.parm"
    )
    defaults_sha256: str = "5e01345b45d1c6190b28bece5638bbdd4cf1cce35e05bbbf480ab24d2b51aa0e"

    @property
    def custom_version(self) -> str:
        """First 8 hex digits of the commit, as sent in flight_custom_version."""
        return self.commit[:8]


@dataclass(frozen=True)
class SitlSettings:
    # Kept outside both repositories, next to the firmware repository.
    install_dir: Path = REPO_ROOT.parent / "ardupilot-sitl"
    model: str = "+"  # what sim_vehicle.py uses for "-f quad"
    # Real time: the vehicle clock estimate (vehicle.VehicleClock) assumes that
    # SITL time runs at the rate of the local clock; it only follows slow drift.
    speedup: int = 1
    instance: int = 0  # TCP port 5760 + 10 * instance
    # ArduPilot's default SITL location "CMAC" (Tools/autotest/locations.txt),
    # kept until the flying site is known (decided on 2026-12-30).
    home: str = "-35.363261,149.165230,584,353"
    # Loaded after copter.parm, in this order (later files win).
    param_files: tuple = (CONTROLLER_PARM, SITL_OVERRIDES_PARM)

    @property
    def port(self) -> int:
        """SERIAL0, TCP; SITL does not boot before a client connects here."""
        return 5760 + 10 * self.instance

    @property
    def serial1_port(self) -> int:
        return 5762 + 10 * self.instance


@dataclass(frozen=True)
class FlightSettings:
    # Stage 1 task: take off to 10 m, one setpoint every 100 ms.
    takeoff_alt_m: float = 10.0
    setpoint_period_s: float = 0.1
    # Our MAVLink identity, also for the ESP32 board (decided on 2026-12-30).
    # Not 255, so that a ground station with the default sysid 255 can be told
    # apart: stage 2 sets MAV_GCS_SYSID to this sysid. 191 is
    # MAV_COMP_ID_ONBOARD_COMPUTER, the role of the ESP32 board.
    sysid: int = 245
    compid: int = 191
    heartbeat_period_s: float = 1.0
    # ASSUMPTION: 50 Hz is enough to catch the peak error at 3 m/s (6 cm apart).
    position_rate_hz: float = 50.0
    # ASSUMPTION: timeouts for a 20-core desktop; raise them on a slow machine.
    connect_timeout_s: float = 30.0
    ready_timeout_s: float = 120.0  # EKF and GPS ready, GUIDED and arming accepted
    retry_period_s: float = 2.0  # between rejected mode/arm attempts
    command_ack_timeout_s: float = 3.0
    takeoff_timeout_s: float = 60.0
    land_timeout_s: float = 120.0
    # ASSUMPTION: takeoff counts as finished within 0.2 m of the target altitude,
    # then the copter hovers for settle_s before the trajectory starts.
    takeoff_tolerance_m: float = 0.2
    settle_s: float = 3.0
    # ASSUMPTION: first setpoint this far in the future, so it is never late.
    start_lead_s: float = 0.5
    # Decided on 2026-12-30: after the last point the final setpoint is held
    # this long and the error is still counted: overshoot at the stop matters
    # for a show.
    hold_s: float = 3.0


@dataclass(frozen=True)
class Acceptance:
    # Stage 1 "done" criterion: max 3D error below 1 m in at least one variant.
    max_error_m: float = 1.0
    # ASSUMPTION: the maximum is only trusted when samples cover the whole
    # window without a gap longer than this (0.3 m of flight at 3 m/s).
    max_sample_gap_s: float = 0.1


@dataclass(frozen=True)
class FailsafeSettings:
    """Stage 2: failures injected into a flight, and how the reaction is measured."""

    # The observer on SERIAL0 never sends a heartbeat. Its sysid is neither 255
    # (a default ground station) nor 245 (the board); 25 = MAV_COMP_ID_USER1.
    observer_sysid: int = 250
    observer_compid: int = 25
    # Telemetry the observer asks for, Hz. HEARTBEAT gives mode and arming state.
    # ASSUMPTION: 10 Hz resolves a reaction to 0.1 s; positions as in stage 1.
    telemetry_hz: tuple = (("HEARTBEAT", 10), ("GLOBAL_POSITION_INT", 50), ("SIM_STATE", 50),
                           ("EXTENDED_SYS_STATE", 10), ("POSITION_TARGET_LOCAL_NED", 10),
                           ("SYS_STATUS", 2), ("GPS_RAW_INT", 5))
    # ASSUMPTION: the board's own faults (b, e, f) start at this trajectory time:
    # mid-circle at full speed (3 m/s), the worst case for drift.
    fault_at_s: float = 30.0
    # ASSUMPTION: b) and e) watch this long before the board lands by itself;
    # longer than GUID_TIMEOUT (3 s) and FS_GCS_TIMEOUT (5 s) together.
    observe_s: float = 20.0
    # The vehicle is airborne when armed and at least this high above home.
    airborne_alt_m: float = 1.0
    # Measured on 2026-12-30: the first setpoint comes 8.0 s after airborne,
    # the board's own LAND 71 s after airborne.
    # ASSUMPTION: the observer injects c) and d) this long after airborne, at
    # about trajectory time 30 s.
    sim_fault_after_airborne_s: float = 38.0
    # a) kills the board `kills` times, once in each equal part of the window
    # after airborne. ASSUMPTION: 68 s covers the climb, the hover and the whole
    # trajectory, and ends 3 s before the board would land by itself.
    kills: int = 10
    kill_window_s: float = 68.0
    # c) SITL's pack drops from 12.6 V to below BATT_LOW_VOLT (10.5 V in SITL)
    # but stays above BATT_CRT_VOLT (9.9 V): the low-battery failsafe alone.
    battery_low_v: float = 10.4
    # ASSUMPTION: a touchdown at most this fast is a landing, not a fall
    # (LAND descends at LAND_SPD_MS, 0.5 m/s by default).
    landing_max_speed_mps: float = 1.0
    # ASSUMPTION: limits of one run, for a 20-core desktop.
    run_timeout_s: float = 360.0  # from the SITL start
    after_disarm_s: float = 10.0  # wait for the touchdown and the board to exit


@dataclass(frozen=True)
class Config:
    ardupilot: ArduPilotPin = field(default_factory=ArduPilotPin)
    sitl: SitlSettings = field(default_factory=SitlSettings)
    flight: FlightSettings = field(default_factory=FlightSettings)
    trajectory: CircleTrajectory = field(default_factory=CircleTrajectory)
    acceptance: Acceptance = field(default_factory=Acceptance)
    failsafe: FailsafeSettings = field(default_factory=FailsafeSettings)


CONFIG = Config()
