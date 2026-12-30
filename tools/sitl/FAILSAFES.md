# SITL: failsafes (stage 2)

`run.sh failsafe` measures how ArduCopter 4.7.3 reacts when something fails in
the middle of the stage 1 flight: the drone board dies, only its setpoints
stop, the battery runs low, the GPS is lost, the copter leaves the geofence,
or the motors are stopped on purpose. For every failure it records the
reaction of the autopilot, the time to that reaction and the horizontal drift
until the copter is on the ground. The SITL setup, the pinned version and the
trajectory are those of stage 1 ([README.md](README.md)).

## Quick start

```sh
tools/sitl/run.sh failsafe                          # everything, 18 runs, ~35 min
tools/sitl/run.sh failsafe --scenarios kill         # only a): 10 kills, ~20 min
tools/sitl/run.sh failsafe --scenarios battery gps  # any subset, one run each
tools/sitl/run.sh failsafe --seed 123               # the same kill moments again
```

Results go to `tools/sitl/results/<time>-failsafe/` (ignored by git):
`summary.md` and `summary.csv` (one row per run), `failsafe.png` and one
directory per run. `failsafe_analyze.py <dir>` redoes the table and the figure
from the recorded files.

Exit code: 0 every kill ended in a landing and every run is valid, 1 not every
kill landed or a run is invalid, 2 wrong arguments, 3 the setup failed (venv,
packages, unit tests, SITL download, parameter files), 4 a run could not be
completed (reason in its `meta.json` and `events.jsonl`).

## The parameter file

`config/ardupilot/chmara-copter.parm` is the file to upload to the flight
controller. SITL loads it after `copter.parm`, and every run reads all its
values back from the autopilot before the flight: a value that is not in
effect, or a name this firmware does not know, stops the run.

| Parameter | Value | 4.7.3 default | Why |
|---|---|---|---|
| `MAV_GCS_SYSID` | 245 | 255 | the board (sysid 245) is the "ground station" of the GCS failsafe |
| `FS_GCS_ENABLE` | 5 | 0 | Land after `FS_GCS_TIMEOUT` without a heartbeat from 245 |
| `FS_GCS_TIMEOUT` | 5 s | 5 s | stage 2 task |
| `FS_OPTIONS` | 16 | 16 | written out; only pilot-controlled modes continue, not GUIDED |
| `FS_EKF_ACTION` | 1 | 1 | Land when the position estimate fails |
| `FS_DR_ENABLE` | 1 | 2 (RTL) | Land; RTL of many drones would cross paths |
| `BATT_FS_LOW_ACT`, `BATT_FS_CRT_ACT` | 1, 1 | 0, 0 | Land; the defaults only warn |
| `BATT_LOW_VOLT`, `BATT_CRT_VOLT` | 14.0 V, 13.2 V | 10.5 V, 0 | ASSUMPTION: 3.5 and 3.3 V per cell of the 4S pack |
| `BATT_LOW_TIMER`, `BATT_FS_VOLTSRC`, `BATT_LOW_MAH`, `BATT_CRT_MAH` | 10 s, 0, 0, 0 | the same | written out: raw voltage only, as the LED current may bypass the sensor |
| `FENCE_ENABLE`, `FENCE_TYPE`, `FENCE_ACTION` | 1, 3, 2 | 0, 7, 1 | maximum altitude and a circle around home; always Land |
| `FENCE_ALT_MAX`, `FENCE_RADIUS`, `FENCE_MARGIN` | 50 m, 100 m, 2 m | 100 m, 300 m, 2 m | ASSUMPTION until the site is known; then add the polygon (`FENCE_TYPE` 7) |

The format is `NAME VALUE` with comments on their own lines only. SITL and
MAVProxy (`param load`, pymavlink 2.4.50) read it the same way; Mission
Planner is UNVERIFIED. `parm.py` is stricter than both: it rejects a comment
after a value (both would accept it, other loaders were not checked) and a
line that ArduPilot would split (it reads 100-byte chunks).

`sitl-overrides.parm` is loaded last and only in SITL. It changes what SITL
cannot represent: the default SITL frame flies on a 3S pack and its thrust
follows the voltage, so the battery thresholds are the same per cell for 3
cells (10.5 and 9.9 V); and the test fence is 30 m, because the stage 1
circle reaches 20 m from home. `tests/test_parm.py` keeps both files
consistent.

## How a run works

```
              SERIAL0 (TCP 5760)                    SERIAL1 (TCP 5762)
failsafe.py ───────────────────── arducopter SITL ───────────────────── board.py
observer, sysid 250/25,                               the drone board: sysid 245/191,
never sends a HEARTBEAT;                              heartbeat every 1 s from the
records the flight, injects                           loop that streams setpoints,
SITL faults, kills board.py                           GUIDED, takeoff, trajectory
```

1. A fresh SITL starts with the three parameter files. It is the `arducopter`
   binary itself, the equivalent of `sim_vehicle.py --no-mavproxy`: there is no
   MAVProxy and no other ground station.
2. `failsafe.py` connects to SERIAL0 as an observer. It never sends a
   heartbeat, so it cannot keep the GCS failsafe from triggering. It asks for
   HEARTBEAT at 10 Hz (mode and arming state), the EKF position at 50 Hz, the
   true position of the simulated copter (`SIM_STATE`) at 50 Hz and a few more
   messages, then checks the parameters.
3. It starts `board.py` on SERIAL1. The board flies exactly as `fly.py` in
   stage 1, in the variant of the scenario. Stage 4 puts the ESP32 board in its
   place (`--serial1=uart:...`).
4. The failure is injected (next section). The observer records until the
   vehicle is disarmed, SITL has reported the touchdown and the board has
   exited.

ArduPilot forwards broadcast messages, heartbeats included, to every link on
which it has heard another system (`MAVLink_routing.cpp`); the observer's
first command makes SERIAL0 such a link. So the observer also sees the
board's heartbeats and when the last one reached the autopilot. A run is
invalid if a heartbeat came from anyone but the autopilot and the board.

## Scenarios

| Name | Task | Variant | Failure | Injected |
|---|---|---|---|---|
| `kill` | a) | posvel | `board.py` killed with SIGKILL: heartbeat and setpoints stop together | by the observer; 10 runs, one random moment in each 6.8 s part of the 68 s after takeoff (climb, hover, whole trajectory); the seed is in `plan.json` |
| `stop-pos`, `stop-posvel` | b) | pos, posvel | the board sends no more setpoints; its heartbeat continues | by the board at trajectory time 30 s; after 20 s it commands LAND itself |
| `stop-posvel-gt1` | b), extra | posvel | the same with `GUID_TIMEOUT` 1 s, set for this run only | as above |
| `battery` | c) | posvel | the SITL pack drops from 12.6 to 10.4 V: below `BATT_LOW_VOLT`, above `BATT_CRT_VOLT` | by the observer, 38 s after takeoff (trajectory time about 30 s) |
| `gps` | d) | posvel | the SITL GPS is switched off (`SIM_GPS1_ENABLE` 0, as in ArduPilot's autotests) | as above |
| `fence-pos`, `fence-posvel` | e) | pos, posvel | the targets leave the circle on a straight line at 3 m/s, altitude held | by the board at trajectory time 30 s; after 20 s without a failsafe it commands LAND |
| `disarm` | f) | posvel | `MAV_CMD_COMPONENT_ARM_DISARM` with param1 0, param2 21196 | by the board at trajectory time 30 s |

Trajectory time 30 s is mid-circle at full speed (3 m/s), the worst case for
drift. "Takeoff" is the moment the copter is armed and 1 m above home; the
first setpoint follows 8.0 s later and the board's own LAND 71 s later, so the
kill window ends 3 s before it. `a)` flies `posvel`, the variant chosen in
stage 1; the others use it too unless the task asks for both. All timing
values are `FailsafeSettings` in `config.py`, marked ASSUMPTION.

## What is measured

All times are vehicle times (`time_boot_ms`); messages without a timestamp
get one from the observer's vehicle clock. Positions are the **true**
positions of the simulated copter (`SIM_STATE`), not the EKF estimate, which
is wrong after a GPS loss; the EKF error at touchdown has a column of its own.

| Column | Meaning |
|---|---|
| `inject_t_s`, `phase` | trajectory time and part of the flight of the failure: the kill, the change of the SITL parameter, the forced disarm, the first runaway target, or for `stop` the last setpoint sent |
| `reaction`, `reaction_s` | the first change of mode or arming state after the failure that the board did not command, and the time to it; mode changes are seen within 0.1 s (HEARTBEAT 10 Hz) |
| `since_heartbeat_s` | a) only: from the last board heartbeat the autopilot forwarded to the reaction |
| `touchdown_s`, `impact_mps` | from the failure to SITL's "SIM Hit ground", and the vertical speed it reports |
| `drift_m`, `excursion_m` | horizontal distance from the true position at the failure to the touchdown, and the largest such distance on the way |
| `reaction_drift_m` | the same from the reaction to the touchdown: what the failsafe itself does. In c) and d) the copter still flies its trajectory until the reaction and in e) the runaway the board commands, so there `drift_m` includes that flight |
| `ekf_error_m` | horizontal distance between the EKF estimate and the true position at the touchdown |
| `outcome` | `landed`: in LAND at the touchdown, at most 1.0 m/s (ASSUMPTION; LAND descends at 0.5 m/s), disarmed afterwards; `fell`: faster than that; `touched down`: anything else |
| `details`, `fc_messages` | what matters for the scenario (stop point, fence crossing, height of the fall) and up to three autopilot messages from the failure to one second after the reaction |
| `valid` | `ok`, or why the run does not count: failed, no takeoff, failure not injected, killed after the board's own LAND, heartbeat from someone else |

The a) criterion: all 10 kills valid, with a `LAND` reaction and the outcome
`landed`.

## Results

One `tools/sitl/run.sh failsafe` on 2026-12-30 (Ubuntu 24.04, 20-core
desktop): 18 runs in 35 min, seed 688785649, exit code 0, every run valid.
Verdict: **PASS: a) 10/10 kills ended in a failsafe LAND and a landing.**

| Run | Failure at [s] | Phase | Reaction | after [s] | after last heartbeat [s] | Touchdown after failure [s] | Impact [m/s] | Drift [m] | Max [m] | Drift after reaction [m] | EKF error [m] | Outcome |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| kill-01 | - | hover | LAND | 4.17 | 5.14 | 28.56 | 0.50 | 0.01 | 0.05 | 0.04 | 0.01 | landed |
| kill-02 | 0.3 | speeding up | LAND | 4.83 | 5.10 | 29.24 | 0.50 | 0.01 | 0.04 | 0.01 | 0.02 | landed |
| kill-03 | 11.4 | cruise | LAND | 4.72 | 5.06 | 27.87 | 0.50 | 9.73 | 11.82 | 2.00 | 0.02 | landed |
| kill-04 | 18.7 | cruise | LAND | 4.61 | 5.32 | 25.56 | 0.50 | 10.43 | 12.02 | 1.56 | 0.02 | landed |
| kill-05 | 20.4 | cruise | LAND | 4.96 | 5.33 | 28.22 | 0.50 | 8.72 | 11.77 | 2.62 | 0.03 | landed |
| kill-06 | 30.3 | cruise | LAND | 4.76 | 5.02 | 30.86 | 0.50 | 9.39 | 11.81 | 2.27 | 0.01 | landed |
| kill-07 | 36.4 | cruise | LAND | 4.61 | 5.00 | 23.61 | 0.50 | 10.52 | 12.01 | 1.48 | 0.02 | landed |
| kill-08 | 46.4 | cruise | LAND | 4.96 | 5.29 | 32.38 | 0.50 | 8.92 | 11.98 | 2.67 | 0.04 | landed |
| kill-09 | 48.3 | cruise | LAND | 4.95 | 5.25 | 32.31 | 0.50 | 8.99 | 12.01 | 2.70 | 0.02 | landed |
| kill-10 | 55.1 | slowing down | LAND | 5.20 | 5.29 | 25.69 | 0.50 | 8.99 | 11.97 | 2.38 | 0.02 | landed |
| stop-pos | 29.9 | cruise | none | - | - | 42.94 | 0.50 | 3.83 | 4.00 | - | 0.02 | landed |
| stop-posvel | 29.9 | cruise | none | - | - | 42.43 | 0.50 | 9.16 | 12.09 | - | 0.01 | landed |
| stop-posvel-gt1 | 29.9 | cruise | none | - | - | 42.80 | 0.50 | 3.20 | 6.03 | - | 0.00 | landed |
| battery | 30.1 | cruise | LAND | 10.11 | - | 30.75 | 0.50 | 20.93 | 21.14 | 3.21 | 0.01 | landed |
| gps | 30.0 | cruise | LAND | 8.02 | - | 28.41 | 0.50 | 24.34 | 24.57 | 11.91 | 0.65 | landed |
| fence-pos | 30.0 | cruise | none | - | - | 42.82 | 0.50 | 20.85 | 21.03 | - | 0.01 | landed |
| fence-posvel | 30.0 | cruise | LAND | 5.85 | - | 28.66 | 0.50 | 20.56 | 20.80 | 2.73 | 0.01 | landed |
| disarm | 30.0 | cruise | disarmed | 0.05 | - | 1.64 | 12.79 | 4.76 | 4.76 | 4.58 | 0.07 | fell |

The autopilot's messages: "GCS Failsafe" in every kill; "Battery 1 is low
10.40V used 412 mAh", "Battery Failsafe" in c); "EKF variance", "EKF
Failsafe: changed to Land Mode" in d); "Circle fence breached", "Manual
recovery started" in e) `posvel`; none in b) and e) `pos`. Per scenario:

- `stop-pos`: stopped 4.3 s after the last setpoint, 0.2 m from its target.
- `stop-posvel`: stopped 6.6 s after the last setpoint, 9.1 m past its target.
- `stop-posvel-gt1`: stopped 4.6 s after the last setpoint, 3.1 m past its target.
- `fence-pos`: the fence (30 m) not crossed: at most 29.9 m from home,
  stopped 7.9 s after the runaway began.
- `fence-posvel`: the fence crossed 5.8 s after the runaway began, at most
  2.9 m outside.
- `disarm`: the motors stopped 11.9 m above the ground.

The ten draws missed the climb: the first kill came 5.9 s after takeoff,
1.5 s after the copter had reached 10 m. An extra run puts it there,
`run.sh failsafe --scenarios kill --kills 1 --seed 43` (kill 2.6 s after
takeoff): LAND 4.42 s after the kill, 5.05 s after the last heartbeat, drift
0.01 m, landed.

`failsafe.png` of the run (in the results directory) draws each path from
the failure to the touchdown. SITL is nearly deterministic: one run of every
scenario b)-f) made the same day before this one differed by at most 0.1 s and
0.1 m.

## What it means for the next stages

1. **a) The GCS failsafe works: every kill ended in a landing.** LAND came
   5.00-5.33 s after the last heartbeat that reached the autopilot:
   `FS_GCS_TIMEOUT` (5 s) plus up to 0.33 s, because the check runs at 3 Hz
   (`Copter::three_hz_loop`). After a kill during the trajectory the copter
   flies on along the last velocity for `GUID_TIMEOUT` (3 s), so it stops
   8.7-10.5 m from where the board died; killed in the climb or the hover
   it stays where it was. All failsafe LANDs first hold position for 4 s
   (`set_mode_land_with_pause`), then descend at 0.5 m/s: from 10 m the copter
   is on the ground about 24-32 s after the kill.
2. **b) Nothing happens when only the setpoints stop.** While the heartbeat
   arrives, ArduCopter stays in GUIDED and hovers for as long as it lasts (20 s
   watched). `pos` stops at the last target (0.2 m from it, after catching up
   the 1.3 s lag of stage 1). `posvel` flies on along the last velocity, stops
   9.1 m past the last target and comes back about 3 m (the stop overshoots);
   with `GUID_TIMEOUT` 1 s it stops 3.1 m past it. So:
   - stage 6 must watch the age of the setpoints itself and command LAND: the
     autopilot will not;
   - stage 4: the heartbeat comes from the loop that computes the positions,
     so a frozen loop stops both; a position source that freezes while the
     loop runs is again a stage 6 check;
   - `GUID_TIMEOUT` 1 s cut the distance past the last target from 9.1 to
     3.1 m and the largest one from 12.1 to 6.0 m. After a dead board (a) the
     autopilot carries the target on in the same way, so the same should hold
     there (not measured). At 10 setpoints per second, 1 s still allows 10
     lost ones in a row. Not changed in the parameter file: a decision for
     stage 6.
3. **c) Battery:** LAND 10.1 s after the voltage fell below the threshold
   (`BATT_LOW_TIMER` 10 s), then 3.2 m to the touchdown (braking from 3 m/s,
   the 4 s hold, the descent). Until then the copter flew on with the low
   pack. The board (stage 6) has to react earlier and with hysteresis; the
   autopilot's failsafe is the last line.
4. **d) GPS lost:** "EKF variance" and the EKF failsafe after 8.0 s, then a
   LAND without position control: the copter coasted 11.9 m from the reaction
   to the touchdown. This is SITL without wind and with a perfect IMU;
   outdoors the drift will be larger. Until the reaction the copter flew its
   trajectory on the inertial estimate.
5. **e) Geofence:** GUIDED silently rejects targets outside the fence
   (`ModeGuided::set_pos_vel_accel_NED_m`). With `pos` the copter stopped
   29.9 m from home, at the 30 m fence, and hovered there without any
   failsafe. With `posvel` the autopilot carried the last accepted target on:
   the copter crossed the fence 5.8 s after the runaway began, LAND followed
   within 0.1 s (the fence is checked at 25 Hz, and its LAND has no 4 s hold)
   and it got 2.9 m outside. "Manual recovery started" is printed on any mode
   change during a breach (`Copter::set_mode`) and only pauses further fence
   actions. Stage 7 should keep every choreography well inside the fence: a
   target outside it is simply ignored.
6. **f) Motors stopped:** disarmed 0.05 s after the command; the copter fell
   from 11.9 m in 1.6 s, 4.8 m on, at 12.8 m/s. KILL works, and the copter
   falls along its path: the area under the show must be clear (stages 5
   and 6).

What these numbers are not: SITL's default frame is a 3 kg quad on a 3S pack,
with no wind, a perfect GPS (until d) and a perfect IMU. The times come from
the autopilot's logic and should carry over to the real controller; the
distances depend on the airframe and the wind and will be larger outdoors.

## Files

| File | Purpose |
|---|---|
| `failsafe.py` | one stage 2 run per scenario: SITL, observer, board, failure |
| `scenarios.py` | the scenarios and the kill moments (pure, tested) |
| `board.py` | the drone board played by a script; stage 4 puts the ESP32 in its place |
| `observer.py` | the files the observer writes |
| `failsafe_analyze.py` | reaction, timing and drift of every run; the table |
| `failsafe_plot.py` | the figure |
| `sitl-overrides.parm` | SITL-only changes to the controller's parameter file |

Each run directory holds `meta.json` (scenario, settings, errors, heartbeat
sources), `events.jsonl` (autopilot messages, state changes, the failure),
`positions.csv` (EKF), `truth.csv` (`SIM_STATE`), `states.csv`,
`board_heartbeats.csv`, `targets.csv` (the target GUIDED is flying to,
`POSITION_TARGET_LOCAL_NED`), `sensors.csv` (battery voltage, GPS fix),
`observer.tlog`, `sitl.log`, `sitl/logs/*.BIN` (DataFlash) and `board/` with
the board's own log, setpoints and `events.jsonl`.
