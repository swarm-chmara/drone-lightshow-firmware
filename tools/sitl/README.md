# SITL: trajectory tracking in ArduCopter (stage 1)

`run.sh` flies a 60 s trajectory in ArduPilot's software-in-the-loop simulator
(SITL) and measures how far the copter is from where it should be at each
moment. It compares the two ways of streaming targets with
`SET_POSITION_TARGET_GLOBAL_INT` that the drone board can use later:
position only, and position with velocity.

Stage 2 (`run.sh failsafe`) measures how the autopilot reacts to failures in
the same simulator: see [FAILSAFES.md](FAILSAFES.md). Both stages run SITL with
the flight controller's parameter file, `config/ardupilot/chmara-copter.parm`.

## Quick start

```sh
tools/sitl/run.sh                     # ~5 min, both variants, results in tools/sitl/results/<time>/
tools/sitl/run.sh --variants posvel   # one variant
tools/sitl/run.sh --out tools/sitl/results/my-run
```

Requirements: Linux x86-64, Python 3.12 with `venv` (Ubuntu: `sudo apt install
python3-venv`), internet on the first run, free TCP port 5760. Nothing is
installed globally. The Python packages, pinned in `requirements.txt`, go to
`tools/sitl/.venv/`. The simulator goes to `../ardupilot-sitl/Copter-4.7.3/`
next to the repository, outside of it.

Exit code: 0 at least one variant meets the criterion, 1 none does, 2 wrong
arguments, 3 the setup failed (venv, packages, unit tests, SITL download or a
parameter file; the message says which), 4 a flight failed (reason in
`meta.json` and `sitl.log` of that variant).

Unit tests (also run by `run.sh` before flying and by the `sitl-tools` CI job):

```sh
tools/sitl/.venv/bin/python -m unittest discover -s tools/sitl/tests -t tools/sitl
```

For one file add `-p test_parm.py`. Keep `-t tools/sitl`: from the repository
root a bare `import config` would find the `config/` directory instead of
`tools/sitl/config.py`.

## ArduPilot version

| | |
|---|---|
| Tag | `Copter-4.7.3`, the latest Copter stable of the 4.7 line on 2026-12-29 (4.7.4 is in beta) |
| Commit | `d9c5097c3d8333435712ffed86bca8ce00c4bb46` |
| SITL binary | <https://firmware.ardupilot.org/Copter/stable-4.7.3/SITL_x86_64_linux_gnu/arducopter> |
| Flight controller | <https://firmware.ardupilot.org/Copter/stable-4.7.3/SpeedyBeeF405AIO/> (`arducopter.apj`, `arducopter_with_bl.hex`), same commit |

The flight controller gets the same release. The pinned values are in
`config.py`. Each run checks that SITL reports version 4.7.3, type official,
commit `d9c5097c` (`AUTOPILOT_VERSION`), and stops otherwise.

UNVERIFIED: the `SpeedyBeeF405AIO` board definition describes the "SpeedyBee
F405 AIO 40A Bluejay" (ICM-42688P, SPA06-003 barometer, 1 MB flash) and does
not mention board revisions. Check that our board (not "V2") has these parts
before flashing.

### Prebuilt binary or own build?

The prebuilt binary is enough; nothing has to be cloned or built:

- firmware.ardupilot.org publishes it for every stable release. It is
  statically linked (runs on Ubuntu 24.04 without extra libraries) and its
  `git-version.txt` names the commit of the tag;
- it has what this and the next stages need: it runs without MAVProxy (the
  scripts talk to TCP 5760 directly) and accepts `--defaults`, `--home` and
  `--serial1=uart:...` (stage 4);
- `fetch_sitl.py` checks the SHA-256 of the binary and of `copter.parm`, the
  defaults that `sim_vehicle.py` loads for a quad, taken from the same tag. A
  moved tag or a broken download stops the run instead of changing the
  simulator unnoticed.

Build from source only to patch or debug ArduPilot, or on another CPU
(outside the repositories; the prerequisites script uses sudo):

```sh
git clone --branch Copter-4.7.3 --recurse-submodules https://github.com/ArduPilot/ardupilot ../ardupilot
cd ../ardupilot
Tools/environment_install/install-prereqs-ubuntu.sh -y
./waf configure --board sitl && ./waf copter     # -> build/sitl/bin/arducopter
```

and fly with it (the version check still requires 4.7.3 at commit `d9c5097c`):

```sh
tools/sitl/run.sh --sitl-binary ../ardupilot/build/sitl/bin/arducopter \
    --sitl-defaults ../ardupilot/Tools/autotest/default_params/copter.parm
```

## What a run does

For each variant a fresh SITL starts in its own directory (EEPROM, DataFlash
logs), with `--model + --defaults copter.parm` as `sim_vehicle.py -f quad`
does, at ArduPilot's default SITL location (CMAC, Australia; kept until the
flying site is known). Two more parameter files follow `copter.parm`: the
flight controller's `config/ardupilot/chmara-copter.parm` and
`sitl-overrides.parm`, which changes only what SITL cannot represent (its 3S
pack, the test geofence; see [FAILSAFES.md](FAILSAFES.md)). Then `fly.py`:

1. connects to TCP 5760 as sysid 245, compid 191 (onboard computer, the
   identity the drone board will use too) and sends a heartbeat every second
   from the same loop that streams the setpoints;
2. checks the version, reads every parameter of the two files back from the
   autopilot (a misspelt name stops the run) and asks for
   `GLOBAL_POSITION_INT` at 50 Hz;
3. waits for the end of the autopilot boot, then sets GUIDED and arms,
   retrying until the copter is ready (about 45 s after start, when the EKF
   uses GPS);
4. takes off to 10 m (`MAV_CMD_NAV_TAKEOFF`) and hovers 3 s;
5. streams one `SET_POSITION_TARGET_GLOBAL_INT` every 100 ms of vehicle time:
   601 points over 60 s, then the last point for 3 s more;
6. switches to LAND and waits for the disarm.

Variants (`type_mask`, bit set = field ignored, from
<https://ardupilot.org/dev/docs/copter-commands-in-guided-mode.html>):

| Variant | type_mask | Used fields |
|---|---|---|
| `pos` | 3576 | position |
| `posvel` | 3520 | position and velocity |

Both variants send the same values; only the mask differs. Altitude is
relative to home (`MAV_FRAME_GLOBAL_RELATIVE_ALT`).

Trajectory (`trajectory.py`): a circle of radius 10 m flown counter-clockwise
from the hover point, with its centre 10 m east of it. The horizontal speed
ramps 0 → 3 m/s in the first 5 s and back to 0 in the last 5 s (smootherstep,
so speed and acceleration start and end at zero). Altitude is
10 m + 2 m · sin(angle on the circle). Peak values: speed 3.06 m/s (0.6 m/s
vertically), acceleration 1.17 m/s².

The 5 s ramps keep the acceleration well below the 2.5 m/s² that GUIDED
allows (`WP_ACC`, applied in `ModeGuided::pva_control_start`). Shorter ramps
fail: with `posvel`, ramps of 1 s and 2 s (peaks 5.6 and 2.8 m/s²) gave
2.02 m and 1.21 m, as the copter lagged at the start and overshot the stop.
A 10 s ramp gave the same 0.58 m as 5 s (2026-12-30, by changing `ramp_s`).

## How the error is measured

For each `GLOBAL_POSITION_INT` sample the reference is evaluated at the same
vehicle time: `t = time_boot_ms − t0`, where `t0` is the vehicle time of the
first setpoint. The error is the 3D distance between the reported position
and the reference. Window: `t0` to the end of the hold, 63 s, about 3150
samples. The hold counts because an overshoot at the stop matters in a show
(see the short ramps above).

- The script sends setpoint k when its estimate of the vehicle clock reaches
  `t0 + k · 100 ms`. The estimate comes from the `time_boot_ms` of incoming
  messages (`vehicle.VehicleClock`), so a drift of the SITL clock does not
  shift the reference. In the runs so far no setpoint was more than 2 ms late
  (`max_late_ms`).
- Latitude and longitude are converted to metres with ArduPilot's own
  spherical model (`geo.py`). Rounding to 1e-7° adds below 1 cm.
- The position is the autopilot's EKF estimate. In SITL the simulated GPS is
  perfect and there is no wind. The numbers therefore show how well the
  controller follows the setpoints, not where a real drone would be: on a real
  flight the GPS error (about 1 m) comes on top.
- A variant passes when the flight completed, the samples cover the whole
  window without a gap over 100 ms, and the maximum error is below 1 m.

`summary.md` also gives two numbers that explain the error:

- `lag_s`: the constant delay that best fits the flight to the reference
  (how late the copter flies);
- `max_path_m`: the largest distance from the reference path regardless of
  timing (how wrong the shape is).

## Results

Five complete runs on 2026-12-29 (Ubuntu 24.04, 20-core desktop), one of them
from scratch: new venv, new download of SITL. SITL is nearly deterministic:
the maximum errors differed by 2 mm at most between runs.
Values from `summary.md`; a range is given where the runs differ.

| Variant | type_mask | Max 3D error | RMS | Lag | Max distance from path | Max vertical | Criterion |
|---|---|---|---|---|---|---|---|
| `pos` | 3576 | 3.89 m | 3.54 m | 1.26–1.27 s | 0.44 m | 0.35 m | fail |
| `posvel` | 3520 | 0.58 m | 0.52 m | 0.08 s | 0.52–0.53 m | 0.04 m | **pass** |

Samples: 3150 per variant, largest gap 20 ms. Setpoints at most 1.9 ms late.

- **`pos`**: the copter flies the right shape (at most 0.44 m from the path)
  but 1.27 s late; at 3 m/s that is 3.8 m. ArduPilot treats every
  position-only target as a point to stop at: `AC_PosControl::input_pos_NED_m()`
  shapes a path that ends with zero velocity, so the copter always trails the
  moving target. The altitude plot shows the same delay.
- **`posvel`**: the delay almost disappears (0.08 s, about 0.25 m along the
  path). What is left is an offset of about 0.5 m outward on the circle (see
  the acceleration note below), constant during the cruise. The maximum,
  0.58 m, leaves 0.42 m to the criterion; this is in SITL, without GPS error
  and wind.
- So: stream position **with velocity** (type_mask 3520). Position alone is
  not enough for a moving choreography.

## Things to know for the next stages

- **SITL keeps running when a client disconnects.** It boots only after a
  client has connected to SERIAL0 (TCP 5760); after that a client on SERIAL0 or
  SERIAL1 (TCP 5762) may disconnect and connect again. (An earlier version of
  this note said that SITL exits when the SERIAL0 client disconnects: that is
  true only for Cygwin builds, `AP_HAL_SITL/UARTDriver.cpp`; the "Exitting" in
  the logs came from our own SIGTERM. Checked by experiment on 2026-12-30.)
  Stage 2 keeps an observer on SERIAL0 and the board on SERIAL1.
- **A mode set during the boot does not stay.** In every run a GUIDED
  accepted in the first seconds was replaced by STABILIZE when the heartbeat's
  `system_status` changed from BOOT to STANDBY. In one early run arming then
  succeeded in STABILIZE and the takeoff was refused. `fly.py` sets the mode
  only after BOOT and checks mode and arming from the same heartbeat. The
  drone board will need the same sequence (stage 4).
- **Acceleration is ignored with `GLOBAL_INT` in 4.7.3.** With position and
  velocity set, `SET_POSITION_TARGET_GLOBAL_INT` calls `set_pos_vel_NED_m()`
  without the acceleration (`ArduCopter/GCS_MAVLink_Copter.cpp`).
  `SET_POSITION_TARGET_LOCAL_NED` passes it to `set_pos_vel_accel_NED_m()`.
  The ~0.5 m outward offset of `posvel` on the circle is the centripetal
  acceleration (v²/R = 0.9 m/s²) that the controller has to produce from a
  position error. Feeding the acceleration could reduce it; this was not
  tested.
- **When setpoints stop.** With position and velocity, the autopilot moves
  the target along the last velocity between setpoints
  (`AC_PosControl::input_pos_vel_accel_NE_m`) and sets the velocity to zero
  only after `GUID_TIMEOUT` (3 s by default;
  `ModeGuided::posvelaccel_control_run`). In `pos` the copter stops at the
  last point. Measured in stage 2 b), see [FAILSAFES.md](FAILSAFES.md).
- **The flight controller build has fewer features than SITL.** The 4.7.3
  `SpeedyBeeF405AIO` build (1 MB flash) lists the fence and MAVLink signing as
  enabled and Lua scripting as disabled (`features.txt` next to the firmware).
  Check that file before relying on a feature that SITL has.
- **Parameter names changed in 4.7.** For example `WPNAV_SPEED` → `WP_SPD`
  (m/s) and `SYSID_MYGCS` → `MAV_GCS_SYSID` (default 255; `MAV_GCS_SYSID_HI`
  can extend it to a range of sysids).
- **The MAVLink identity decides the GCS failsafe.** In 4.7.3 only heartbeats
  from `MAV_GCS_SYSID` keep the GCS failsafe from triggering, and only that
  sysid may send RC override and manual control
  (`GCS_MAVLINK::handle_heartbeat`, `handle_rc_channels_override`,
  `handle_manual_control`). The failsafe starts counting after the first such
  heartbeat (`Copter::failsafe_gcs_check`). The parameter file
  (`config/ardupilot/chmara-copter.parm`) sets it to 245, so a ground station
  with sysid 255 can neither hide a dead drone board nor use RC override.
- On the SpeedyBee F405 AIO, SERIAL1 is wired to the Wi-Fi module and cannot
  be used. SERIAL4 (UART4) is free for a MAVLink link to our board. Source:
  the board's README in the ArduPilot repository.
- **The SITL location does not change the result.** A run at 51.11 N,
  17.03 E (2026-12-30, by changing `home`) gave errors within 1 cm of CMAC
  (`posvel` 0.574 m, `pos` 3.888 m).
  Set `home` to the flying site once it is known, so that a polygon fence
  and the show origin (stage 7) are tested with real coordinates; stage 2 e)
  uses a circle around home, which needs no site.

## Files

| File | Purpose |
|---|---|
| `run.sh` | the one command: venv, tests, SITL download, flights, analysis |
| `config.py` | pinned version and hashes, SITL settings, thresholds (`ASSUMPTION`) |
| `fetch_sitl.py` | downloads and verifies the SITL binary and its defaults |
| `parm.py` | reads `.parm` files strictly, compares them with the autopilot |
| `sitl-overrides.parm` | SITL-only changes to the controller's parameter file |
| `trajectory.py` | reference trajectory and the stage 2 runaway (pure math) |
| `geo.py` | metres ↔ latitude/longitude, the same model as ArduPilot |
| `sitl.py` | starts and stops one SITL process |
| `vehicle.py` | MAVLink link: commands with ACK, parameters, heartbeat, vehicle clock |
| `fly.py` | flies the variants and records them |
| `analyze.py` | error at the same vehicle time, summary, verdict |
| `plot.py` | the figure (`tracking.png`) |
| `board.py`, `failsafe.py`, `observer.py`, `scenarios.py`, `failsafe_*.py` | stage 2, see [FAILSAFES.md](FAILSAFES.md) |
| `tests/` | unit tests (`unittest`, no extra packages) |

Output of a run, in `results/<time>/` (ignored by git):

| File | Content |
|---|---|
| `summary.md`, `summary.csv` | one row per variant, with the verdict |
| `tracking.png` | top view, 3D error and altitude over time |
| `<variant>/positions.csv` | every `GLOBAL_POSITION_INT`, vehicle time |
| `<variant>/setpoints.csv` | every setpoint: due and sent time, values |
| `<variant>/errors.csv` | reference, position and error per sample |
| `<variant>/meta.json` | settings, home, `t0`, events and autopilot messages |
| `<variant>/flight.tlog` | all received MAVLink (MAVExplorer, `mavlogdump.py`) |
| `<variant>/sitl/logs/*.BIN` | DataFlash log of the autopilot |
| `<variant>/sitl.log` | SITL console output |
