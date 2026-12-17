# Precision Landing Controller (landing-pilot)

A landing controller for ArduPilot Copter, written as a Lua script that runs inside the autopilot. The script is a small state machine: it takes the vehicle to a hold above a landing point, descends at a set rate while steering back toward the point, slows down near the ground, and stops the approach with a declared abort when one of its checks fails.

Built by Collin Craig: `lua/prec_land_fsm.lua` and `lua/day1_heartbeat.lua`.

This README, the results packaging in `results/` and the test harness ([precision-landing-lab](https://github.com/CollinCraig/precision-landing-lab)) were built with AI coding agents. The Git history keeps the two apart: commits by Collin Craig hold his code, and commits by a "Landing Lab Agent" identity hold the rest.

The names `day1` to `day5` in Collin's commit messages and in `results/day5-dev-sweep-v1/` are curriculum steps from his Lua Lab guide. They are not calendar days: his four commits all carry the date 2026-11-29.

More about the author: https://collincraig.dev

## Files

| File | What it is |
|---|---|
| `lua/prec_land_fsm.lua` | The landing controller (state machine, parameters, abort guards). |
| `lua/day1_heartbeat.lua` | A 1 Hz telemetry smoke-test script: once a second it sends a GCS status message (`STATUSTEXT`) with the time, flight mode, EKF height and rangefinder distance. It commands nothing. |
| `results/day5-dev-sweep-v1/` | Plots, table and per-run data of a 100-run simulator sweep of the controller. `SOURCE.md` there lists where each file came from and its SHA-256. |

The script targets ArduPilot Copter 4.7. The sweep below used a local build of Copter 4.7.2 (`fb77356`).

## How the controller works

The script runs every 100 ms. It has six states.

| State | What happens | Leaves when |
|---|---|---|
| `PRECHECK` | Waits. Commands nothing until one of the two entry conditions below is met. | An entry condition is met (to `TAKEOFF` or `HOLD`), or `vehicle:start_takeoff()` is refused (to `ABORT` with `TAKEOFF_REJECTED`). |
| `TAKEOFF` | The autopilot climbs to `PLL_TO_ALT_M` after `vehicle:start_takeoff()`. | Height within 0.5 m of the target and vertical speed below 0.25 m/s for 1 s (to `HOLD`). After 30 s: abort `TAKEOFF_TIMEOUT`. |
| `HOLD` | Lets GUIDED mode hold while waiting for horizontal speed to settle. | At least `PLL_HOLD_S` seconds in the state and horizontal speed below 0.5 m/s (to `DESCENT`). After 20 s: abort `HOLD_TIMEOUT`. |
| `DESCENT` | Sends a velocity target each cycle: down at `PLL_DESC_VZ`, or at `PLL_FLARE_VZ` at or below `PLL_FLARE_M`, with horizontal steering toward the target point. | Touchdown confirmed (to `TOUCHDOWN`). After 60 s: abort `DESCENT_TIMEOUT`. |
| `TOUCHDOWN` | The script has requested LAND mode so that the autopilot finishes the landing and disarms. It sends one status message when the vehicle is disarmed. | Final state. |
| `ABORT` | The script has stopped its approach (see "Abort and recovery"). | Final state. |

Height in `DESCENT` is the downward rangefinder distance when the rangefinder reports good data, and the EKF height otherwise. Touchdown is confirmed when, for 0.8 s without a break, either the height is at or below 0.35 m with a vertical speed of at most 0.20 m/s, or the autopilot no longer reports that the vehicle is flying.

Horizontal steering is proportional: the velocity command on each axis is the position error times `KP_XY` (0.8 per second), limited to `MAX_VXY` (1.5 m/s) on each axis. These two values are constants in the script, not parameters. Position comes from the EKF. The script has no pad sensor: the target point is a position, not a detected marker.

### Two ways in

**Ground start in GUIDED.** When the EKF is healthy, GPS has a 3D fix or better, the vehicle is armed in GUIDED and is not flying, the script starts a takeoff to `PLL_TO_ALT_M`. The target point is the position at that moment, so the vehicle lands where it took off. The script does not arm the vehicle and does not select GUIDED itself.

**Handover from AUTO.** When the EKF is healthy, GPS has a 3D fix or better, and the vehicle is armed and flying a mission in AUTO above 1.5 m, the script reads a pad offset in metres from two parameters: `SCR_USER1` (north) and `SCR_USER2` (east). The script compares them with the EKF position relative to the EKF origin. When the horizontal distance to that point is at most 0.8 times `PLL_MAX_DRIFT` (1.2 m with the default), the script requests GUIDED and goes straight to `HOLD` with the pad offset as the target point. The proportional steering then pulls the vehicle onto the pad during the descent.

### Parameters

The script adds a parameter table with the prefix `PLL_` (table key 78, 10 parameters).

| Parameter | Default | Unit | Meaning |
|---|---|---|---|
| `PLL_ENABLE` | 1 | 0 or 1 | 0 switches the script off. In `PRECHECK` it then does nothing. In `TAKEOFF`, `HOLD` or `DESCENT` it aborts with `DISABLED`. |
| `PLL_TO_ALT_M` | 10.0 | m | Takeoff height for the ground start. |
| `PLL_HOLD_S` | 3.0 | s | Shortest time in `HOLD`. |
| `PLL_DESC_VZ` | 0.8 | m/s, down | Descent rate above the flare height. |
| `PLL_FLARE_M` | 2.0 | m | Height at or below which the flare rate applies. |
| `PLL_FLARE_VZ` | 0.3 | m/s, down | Descent rate at or below the flare height. |
| `PLL_MAX_DRIFT` | 1.5 | m | Largest horizontal distance from the target point in `HOLD` and `DESCENT`. Also sets the handover distance (0.8 times this value). |
| `PLL_MAX_TILT` | 25.0 | degrees | Largest roll or pitch angle. |
| `PLL_SENS_TMO` | 500 | ms | Longest time without a healthy EKF position, and longest time without good rangefinder data where that check applies. |
| `PLL_SRC_DIFF` | 1.5 | m | Largest difference between EKF height and rangefinder distance in `DESCENT`. |

The handover also reads `SCR_USER1` and `SCR_USER2`, which are ArduPilot's own scripting parameters.

### Abort guards

The guards run every cycle in `TAKEOFF`, `HOLD` and `DESCENT`, before the state logic. Each one sends a status message that starts with `PLL-ABORT:` and moves the script to `ABORT`.

Two checks come first:

- `PILOT_OVERRIDE`: the flight mode is no longer GUIDED. The script cannot see who changed the mode, so a mode change by an ArduPilot failsafe is reported the same way as a mode change by the pilot.
- `DISARMED`: the vehicle is no longer armed.

Then five sensor and motion guards:

1. `ABORT_EKF_STALE`: no healthy EKF position for longer than `PLL_SENS_TMO`.
2. `ABORT_RNG_TIMEOUT`: no good rangefinder data for longer than `PLL_SENS_TMO`. This guard is active only in `DESCENT`, only after the rangefinder has given good data at least once (`rng_seen`), and only while the EKF height is above 0.4 m and at or below 5.0 m. Outside that band the timer is reset, so the rangefinder's blind zone near the ground does not cause an abort.
3. `ABORT_ALT_DIVERGENCE`: in `DESCENT`, when both readings are valid, EKF height and rangefinder distance differ by more than `PLL_SRC_DIFF`.
4. `ABORT_TILT`: roll or pitch is above `PLL_MAX_TILT`.
5. `ABORT_DRIFT`: in `HOLD` or `DESCENT`, the vehicle is more than `PLL_MAX_DRIFT` from the target point.

Other abort reasons are `DISABLED`, `TAKEOFF_REJECTED` (the autopilot refused the takeoff) and the three state timeouts in the table above.

### Abort and recovery

For `PILOT_OVERRIDE`, `DISARMED` and `DISABLED` the script changes nothing: someone else already has control, or the vehicle is disarmed, or the operator switched the script off.

For every other abort reason the script picks a recovery mode from the EKF height at that moment:

- above 4.0 m, with a healthy AHRS and a home position set: RTL;
- at or below 4.0 m, or when the AHRS is not healthy, home is not set or no position is available: LAND.

`ABORT` and `TOUCHDOWN` are final. The script does not take control again until it is restarted.

## Run it in SITL

SITL loads every `.lua` file in its scripts folder. This repository holds two scripts, so give the simulator a folder that holds only the controller:

```sh
mkdir -p /tmp/pll-fsm
cp lua/prec_land_fsm.lua /tmp/pll-fsm/
```

**With precision-landing-lab (how the results below were made).** In a checkout of that repository, after its setup (`docs/setup-wsl.md`):

```sh
# one interactive simulator with the script loaded
python3 -m lab.supervise -- scripts/sitl-up --lua /tmp/pll-fsm

# the 100-seed sweep, then the plots
python3 -m lab.sweep --lua /tmp/pll-fsm
python3 -m lab.sweep_plot <sweep folder>
```

The sweep flies an AUTO mission (takeoff to 10 m, flight to a pad 20 m north and 10 m east of home, hold), sets `SCR_USER1` to 20 and `SCR_USER2` to 10, and leaves the landing to the script through the AUTO handover. Details are in `docs/lua-scripting.md` and `docs/sweep.md` of that repository.

**With plain ArduPilot SITL (ground start).** These steps follow from the script and from ArduPilot's scripting setup. This path was not part of the sweep.

1. Copy `prec_land_fsm.lua` into the `scripts` folder of the directory where SITL starts.
2. Set `SCR_ENABLE` to 1 and restart the simulator without wiping parameters (no `-w` flag). The `PLL_` parameters appear when the script has loaded. Default Copter SITL has no downward rangefinder configured, so the script falls back to EKF height and the two rangefinder guards stay inactive unless you enable a simulated downward rangefinder.
3. Wait for a GPS fix and a healthy EKF.
4. In MAVProxy: `mode guided`, then `arm throttle`.
5. The script takes off, holds, descends and lands. Its status messages start with `PLL:`, for example `PLL: HOLD -> DESCENT (hold_done)`.

A status message that starts with `Lua:` reports a load error or a run error in a script.

## Results

One sweep of 100 seeded runs in ArduPilot SITL (suite `dev-sweep` version 1 of precision-landing-lab), flown on 2026-11-29 (local date). Each run has its own wind (0 to 8 m/s in this suite) and 67 of the 100 runs have one injected sensor fault during the descent: stale altitude (24 runs), GPS glitch (21) or GPS loss (22). The pad radius is 0.25 m. Touchdown error is measured against simulator truth.

The baseline is ArduPilot's own AUTO mission with a LAND item at the pad, flown over the same 100 seeds earlier on the same day.

| Measure | `prec_land_fsm.lua` | ArduPilot AUTO + LAND baseline |
|---|---|---|
| Runs flown | 100 | 100 |
| Landed on the pad (within 0.25 m) | 85 | 86 |
| On-pad rate (95% Wilson interval) | 0.850 (0.767 to 0.907) | 0.860 (0.779 to 0.915) |
| Landed off the pad | 2 (0.59 m and 2.32 m) | 7 |
| Abort declared by the script | 13 | 0 |
| Runs classed as failsafe | 0 (the 6 runs with an EKF failsafe are classed as abort; see below) | 6 |
| Timeout | 0 | 1 |
| Crash | 0 | 0 |
| CEP50, all runs | 0.033 m | 0.124 m |
| CEP95, all runs | 5.092 m | 8.213 m |
| Largest touchdown error | 22.549 m | 21.266 m |
| Lua errors recorded | 0 | not applicable |

CEP50 and CEP95 are the empirical 50th and 95th percentiles of radial touchdown error (linear interpolation, not a parametric fit) over all runs with a recorded touchdown. That is all 100 runs of each sweep. For the script it includes the 13 aborts. For the baseline it includes the 6 failsafes and the 1 timeout run. All of these runs ended on the ground with a recorded touchdown point.

More detail for the script's runs, recomputed from `runs.csv` with the same percentile method:

| Subset | Runs | CEP50 | CEP95 |
|---|---|---|---|
| Landed on the pad | 85 | 0.030 m | 0.067 m |
| Landed (on or off the pad) | 87 | 0.030 m | 0.081 m |
| All runs | 100 | 0.033 m | 5.092 m |

The 13 aborts:

| Abort reason | Runs | Notes |
|---|---|---|
| `PILOT_OVERRIDE` | 6 | All six had a GPS loss. ArduPilot's EKF failsafe changed the mode to LAND, and the script reported the mode change. No pilot was involved. |
| `ABORT_DRIFT` | 5 | Four with a GPS glitch, one with a GPS loss. |
| `ABORT_TILT` | 2 | One with a GPS loss, one with no injected fault. |

No run is classed as failsafe, because the abort class ranks before the failsafe class in the scoring. The six `PILOT_OVERRIDE` aborts also logged an EKF failsafe message ("EKF variance").

Of the five sensor and motion guards, two fired: `ABORT_DRIFT` (5 runs) and `ABORT_TILT` (2 runs). `ABORT_EKF_STALE`, `ABORT_RNG_TIMEOUT` and `ABORT_ALT_DIVERGENCE` never fired: no run in `runs.csv` has one of these abort reasons.

- `ABORT_RNG_TIMEOUT` and `ABORT_ALT_DIVERGENCE` were inactive, because the sweep had no simulated rangefinder. The harness sets no rangefinder parameter, and the default parameters of Copter SITL configure none. In the code, the first guard needs good rangefinder data at least once (`rng_seen`) and the second needs a rangefinder reading in the same cycle. Without a rangefinder, the script used EKF height for the whole descent.
- `ABORT_EKF_STALE` was active but did not trigger. In the six GPS-loss runs with an EKF failsafe, the failsafe acted first: it changed the mode, and the script's mode check, which runs before the five guards, reported `PILOT_OVERRIDE`.

This sweep therefore says nothing about how those three guards behave.

Three aborts ended in RTL and landed at home, 22.33 to 22.55 m from the pad. They set the largest touchdown error. The other ten aborts ended in LAND, 1.19 to 6.16 m from the pad.

How to read this: the on-pad rate is about the same as the baseline (85 against 86 of 100, and the intervals overlap). It is not a higher success rate. Over all 100 runs of each sweep, the median touchdown error is 0.033 m for the script against 0.124 m for the baseline, about a quarter.

What the script does about horizontal position, which is where the lower CEP50 comes from:

- In `HOLD` it waits before the descent. It stays for at least `PLL_HOLD_S` (3 s in this sweep, the default) and until horizontal speed is below 0.5 m/s. It sends no position command in this state; GUIDED mode holds.
- In `DESCENT` it steers toward the pad point in every 100 ms cycle, down to the touchdown. The horizontal velocity command on each axis is the position error times 0.8 per second, limited to 1.5 m/s.

The sweep did not measure how much each of the two contributes. This README states only what the script does. It makes no statement about how ArduPilot's LAND handles horizontal position.

The script did not catch every bad case. 15 of its runs did not land on the pad. 2 of them, both with a GPS glitch, landed off the pad without an abort: [seed 5247](results/day5-dev-sweep-v1/runs.csv#L49) at 2.32 m from the pad centre and [seed 5283](results/day5-dev-sweep-v1/runs.csv#L85) at 0.59 m. The other 13 are aborts: 7 came from the script's own drift and tilt guards, and 6 were reported as `PILOT_OVERRIDE` after ArduPilot's EKF failsafe had switched the mode to LAND. The baseline sweep also had 6 runs classed as failsafe, all with a GPS loss.

![Touchdown dispersion of the 100 runs](results/day5-dev-sweep-v1/touchdown-dispersion.png)

![Outcome classes of the 100 runs, split by fault](results/day5-dev-sweep-v1/failure-taxonomy.png)

Every run is in [`results/day5-dev-sweep-v1/runs.csv`](results/day5-dev-sweep-v1/runs.csv), and the full table is in [`summary.md`](results/day5-dev-sweep-v1/summary.md) in the same folder.

## Scope and limits

- This is a WSL2 equipment check of the `dev-sweep` version 1 development suite. It is not pinned-container evidence, and the harness marks every record as `equipment-check`.
- It is simulation only: no real hardware, no real aircraft. The wind, the sensor faults and the vehicle are ArduPilot's SITL models.
- It is one simulator, one build, and one sweep of each controller. Repeats of a seed can differ by a few centimetres.
- The suite is a development suite, not a held-out evaluation set.
- The pad position given to the script is simulator truth (`SCR_USER1`, `SCR_USER2`). No camera or marker detection is involved.
- The baseline sweep and the script sweep ran on different commits of the harness (the baseline on an earlier record format). They share the suite file and the ArduPilot build. The baseline files are not in this repository: its numbers come from the saved summary of that sweep.
- The script's counts, Wilson interval and all-runs CEP values are read directly from `summary.md` and `runs.csv` in `results/day5-dev-sweep-v1/`. The subset CEP values are recomputed from `runs.csv`.
- When this sweep ran, the harness had four known limits in its sweep scoring (B2, B3, B5 and B6 of its Build 2 review). They are fixed: the fixes were merged in precision-landing-lab [PR #3](https://github.com/CollinCraig/precision-landing-lab/pull/3) (merge commit `1aaad667`). The sweep was scored again with the fixed rules, and the numbers are identical: 85 on the pad, 2 off the pad, 13 aborts, CEP50 0.033 m, CEP95 5.092 m, and a script takeover in 100 of 100 runs.
- One scoring limit remains. The takeover evidence is a `MODE` record with the reason `SCRIPTING` in the vehicle log. It shows that a script requested the mode, not which script. In this sweep `prec_land_fsm.lua` was the only script loaded (`SOURCE.md`).
- The files in `results/day5-dev-sweep-v1/` are still the output of the harness version that ran the sweep (commit `6a719f9`, see `SOURCE.md`). Their fault-duration column (`Whole duration confirmed (on and off)` in `summary.md`, `fault_whole_duration` in `runs.csv`) took its timing from telemetry replies, which was limit B3, and may overstate the measured fault durations. This README does not use it.
- The per-run records and raw vehicle logs of the sweep are not in this repository. Four statements above rest on them and cannot be checked from the committed files: 0 Lua errors, the EKF failsafe messages on the six `PILOT_OVERRIDE` runs, the mode changes (RTL or LAND after an abort), and the script's takeover in all 100 runs (a `MODE` record with reason `SCRIPTING` in each log).

## License

MIT. See `LICENSE`.
