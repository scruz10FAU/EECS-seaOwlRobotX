# Data used for the communication-pipeline results

This folder holds copies of every input file behind `report_v8/RESULTS_SUMMARY.md` and the per-phase report folders. The originals were not changed. Data can be shared upon request.

## Folder map

| Folder | What it is | Original location |
|---|---|---|
| `phase1_bench/test1` … `test11`, `NOTES.md` | Bench beacon tests: one CSV per pipeline stage, plus the test notes | `tests/elrs_testing/` |
| `ground_gui_sessions/<YYYYMMDD_HHMMSS>/` | 59 ground-laptop sessions: `ocs.log`, `ground.log`, `router.log`, `broker.log`, `mock.log`, `declare.log` | `logs/ground_gui/` |
| `qgc_tlogs/` | 16 QGroundControl telemetry logs (everything the UAV sent to the ground station, with arrival times) | QGC `Telemetry` folder |
| `onboard_ulogs/` | 2 PX4 onboard flight logs (10-28 and 11-11) | QGC `Logs` folder |
| `competition_package/drone_log_package_20261117/` | Competition log package (11/11 and 11/13): router CSVs, OCS logs, `ground.log`, QGC tlogs | received from the team |
| `competition_package/charlie_ocs_20261113T031558Z_rc_boat/ocs.log` | USV team's OCS log for the 11/13 flights | received from the USV team (Charlie) |
| `competition_package/uav1_20261111_from_router_csv.tlog` | tlog rebuilt from the 11/11 router CSV (no QGC tlog exists for that flight) | `RN_logs2/` |

## Rules used in every flight phase

- **Phase assignment.** Each session and each armed segment counts in exactly one phase:
  - flight with no OCS running → 2;
  - not flying, OCS running → 3;
  - flight with the local OCS on the laptop → 4a;
  - flight inside a competition run → 4b.
- **Airborne test (phases 2 and 4a).** An armed segment counts as a flight only if the median throttle is at least 20% while the relative altitude reads at least 1 m. The drone hovers at about 27%.
  - Without this test, altitude drift on the ground (several metres at about 4% throttle) would count as flight.
  - 18 armed ground tests fail the test. They are listed in the "Armed ground tests" section of `summary.md` and are not in any phase.
  - A ground-laptop session counts as a flight session only if it contains an airborne segment.
- **Combining flights.** Counts are added up over all flights in a phase. Rates are totals divided by total armed time. "Longest gap" is the worst value across all flights.
- **OCS heartbeat gaps.** These leave out three kinds of gap:
  - gaps where the OCS logged `STALE telemetry … heartbeat suppressed`;
  - gaps across an OCS restart (the heartbeat seq goes back down, or more than 300 s of silence);
  - gaps longer than 2 s in which the OCS received fewer than 0.1 UAV status messages per second (normal is about 2.3 per second).

  All three mean there was no UAV data to report, not an OCS fault.

## Phase 1: bench, UAV → ground

**Data:** `phase1_bench/test1`–`test11`. Each test has one CSV per stage:
- the published beacons (`elrs_uav.csv` or `published_uav.csv`);
- the UAV bridge relay (`uav_mavlink_relay.csv` or `published_uav.csv`);
- the Windows router's frames sent to WSL (`elrs_to_wsl.csv`, from `elrs_windows_router.py --wsl-log`);
- the ground decoder output (`wsl_output.csv`).

`NOTES.md` gives each test's settings. Tests 1–7 used the original bridge; tests 8–11 used the updated bridge.

**Script:** `tests/elrs_testing/evaluate_beacon_tests.py`. Each beacon is followed through the stages by its `tracking_id`.

| Metric | How it was computed |
|---|---|
| Accuracy | % of beacons whose received fields (position, colour, blink) match what was published |
| Delivery | beacons received at the ground ÷ beacons published |
| Latency | ground receive time − publish time (median over all beacons in the group) |
| Update rate | achieved beacon rate at the ground ÷ configured publish rate |
| Longest gap | longest time between consecutive beacons arriving at the ground |

## Phase 2: flight, UAV → ground (no OCS)

**Data:**
- **QGC tlogs** from 11/08–09: `2026-11-09 10-32-37.tlog` and `2026-11-09 11-41-08.tlog`. They hold 7 airborne flights, all over the rate-limited ELRS bridge, with position sent at 1 Hz.
- **The 10-28 flight:** `onboard_ulogs/log_115_2026-10-28-15-02-30.ulg` together with `qgc_tlogs/2026-10-28 15-07-59.tlog`.
- No ground-laptop session was running for these flights.

**Script:** `tests/analyze_comm_phases.py`.

| Metric | How it was computed |
|---|---|
| Accuracy | 10-28 only. Each position received in the tlog is matched to the onboard estimate by `time_boot_ms` (the drone's own clock), then the horizontal difference is taken. Median 3.3 cm. |
| Delivery | 10-28 only: positions received ÷ positions sent (776/776). The send count comes from gaps in `time_boot_ms`. |
| Latency | 10-28 only: ground arrival time − onboard GPS time, after removing a whole-hour clock offset. Median 0.16 s. |
| Update rate | unique position messages (de-duplicated by `time_boot_ms`) ÷ (armed time × configured rate) |
| Longest gap | longest interval between position sends while airborne |

The other tlog flights have no onboard log, so accuracy, delivery and latency can't be measured for them.

## Phase 3: bench, UAV → ground → OCS

**Data:**
- **38 ground-laptop sessions** in `ground_gui_sessions/` with the OCS running and the drone not flying. Each session's `ocs.log` gives the heartbeats to RoboCommand, the stale and NaN counts and RunStart times. Its `ground.log` gives the RunStart relays and acks and the Restart requests.
- **QGC tlogs** from the same dates, for the command acknowledgements.

| Metric | How it was computed |
|---|---|
| Accuracy | % of OCS heartbeats that were valid: 1 − (stale-suppressed + NaN-field heartbeats) ÷ heartbeats sent |
| Delivery | commands acknowledged ÷ commands relayed (RunStart and Restart, from `ground.log`) |
| Latency | RunStart round trip: OCS receives it from RoboCommand (`ocs.log`) → UAV acknowledges it (`COMMAND_ACK` in the QGC tlog). Median. |
| Update rate | OCS heartbeat rate ÷ 2 Hz target (median of sessions) |
| Longest gap | longest OCS heartbeat gap after the exclusions above |

## Phase 4a: flight, UAV → ground → local OCS

**Data:**
- **3 airborne flights:** 11/10 00:15Z (`2026-11-10 12-34-16.tlog`), and 11/13 00:38Z and 00:56Z (`2026-11-13 09-03-48.tlog`).
- **Their 3 ground-laptop sessions** in `ground_gui_sessions/`, which had the OCS running.

| Metric | How it was computed |
|---|---|
| Accuracy | as in phase 3 (valid OCS heartbeats) |
| Delivery | as in phase 3 (commands acknowledged) |
| Latency | as in phase 3 (RunStart round trip) |
| Update rate | position updates as in phase 2, and OCS heartbeat rate ÷ 2 Hz |
| Longest gap | longest interval between position sends while airborne |

There is no onboard log for these flights, so position accuracy and latency are not measured.

## Phase 4b: competition, UAV → ground → USV team OCS

**Data:**
- **The competition package**, `competition_package/drone_log_package_20261117/`:
  - `router_wsl*.csv` lists every MAVLink message the ELRS router received, with UTC arrival times;
  - `ocs_*.log` and `ground.log` cover the OCS side and the command relay;
  - `qgc_tlogs/` holds the package's QGC tlogs.
- **The USV team's OCS log** for 11/13, `charlie_ocs_20261113T031558Z_rc_boat/ocs.log`. It is matched to the 11/13 run by time.
- **For the 11/11 flight:** `onboard_ulogs/log_152_2026-11-11-09-51-15.ulg` with `uav1_20261111_from_router_csv.tlog`.
- **Local QGC tlogs** `2026-11-11 11-07-41.tlog` and `2026-11-13 11-53-45.tlog`, for the 3 flights.

Airborne windows come from the relative altitude in the router CSV (above 1 m).

| Metric | How it was computed |
|---|---|
| Accuracy | 11/11 only: same method as the 10-28 flight, onboard log vs router-rebuilt tlog. Median 3.5 cm. |
| Delivery | 11/11 only: positions received ÷ positions sent (98.1%). The router CSV also gives Seabird loss and corrupted frames per 100 good frames. |
| Latency | 11/11 positions: router arrival time − onboard GPS time (median 0.48 s). Commands: RunStart → ACK, and OCS `run_start` forwarding (from the OCS logs). |
| Update rate | position updates received ÷ (armed time × 1 Hz) |
| Longest gap | longest interval between position sends while airborne |

The OCS logs also give the team OCS heartbeat rate to RoboCommand for both vehicles.

## How to reproduce

Phase 1:

```
py -3.10 tests\elrs_testing\evaluate_beacon_tests.py --root tests\elrs_testing\data\phase1_bench --tests test1 test2 test3 test4 test5 test6 test7
py -3.10 tests\elrs_testing\evaluate_beacon_tests.py --root tests\elrs_testing\data\phase1_bench --tests test8 test9 test10 test11
```

Phases 2–4b:

```
set D=tests\elrs_testing\data
py -3.10 tests\analyze_comm_phases.py --logs %D%\ground_gui_sessions --tlog-dir %D%\qgc_tlogs ^
  --package %D%\competition_package\drone_log_package_20261117 ^
  --ocs-log %D%\competition_package\charlie_ocs_20261113T031558Z_rc_boat\ocs.log ^
  --onboard %D%\onboard_ulogs\log_115_2026-10-28-15-02-30.ulg "%D%\qgc_tlogs\2026-10-28 15-07-59.tlog" ^
  --onboard %D%\onboard_ulogs\log_152_2026-11-11-09-51-15.ulg %D%\competition_package\uav1_20261111_from_router_csv.tlog
```

The results in `report_v8` come from analysis run `tests/elrs_testing/analysis/comm_phases_20261203_171153`. That run read the same files from their original locations.
