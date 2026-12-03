# Communication metrics, phases 2-4

Generated 2026-12-03 17:06 from 59 ground-GUI sessions and 14 tlogs with flights.

Charts: [phase2_flights_overview.png](phase2_flights_overview.png), [phase4a_flights_overview.png](phase4a_flights_overview.png), [phase4b_flights_overview.png](phase4b_flights_overview.png), [phase3_bench_overview.png](phase3_bench_overview.png), [onboard_vs_ground_log_115_2026-10-28-15-02-30.png](onboard_vs_ground_log_115_2026-10-28-15-02-30.png), [onboard_vs_ground_log_152_2026-11-11-09-51-15.png](onboard_vs_ground_log_152_2026-11-11-09-51-15.png), [flight_log_115_2026-10-28-15-02-30/f1_flight_profile.png](flight_log_115_2026-10-28-15-02-30/f1_flight_profile.png), [flight_log_115_2026-10-28-15-02-30/f2_ground_track.png](flight_log_115_2026-10-28-15-02-30/f2_ground_track.png), [flight_log_115_2026-10-28-15-02-30/f3_latency.png](flight_log_115_2026-10-28-15-02-30/f3_latency.png), [flight_log_115_2026-10-28-15-02-30/f4_position_difference.png](flight_log_115_2026-10-28-15-02-30/f4_position_difference.png), [flight_log_115_2026-10-28-15-02-30/f6_radio_signal.png](flight_log_115_2026-10-28-15-02-30/f6_radio_signal.png), [flight_log_115_2026-10-28-15-02-30/f7_latency_vs_distance.png](flight_log_115_2026-10-28-15-02-30/f7_latency_vs_distance.png), [flight_log_115_2026-10-28-15-02-30/f9_update_intervals.png](flight_log_115_2026-10-28-15-02-30/f9_update_intervals.png), [flight_log_152_2026-11-11-09-51-15/f1_flight_profile.png](flight_log_152_2026-11-11-09-51-15/f1_flight_profile.png), [flight_log_152_2026-11-11-09-51-15/f2_ground_track.png](flight_log_152_2026-11-11-09-51-15/f2_ground_track.png), [flight_log_152_2026-11-11-09-51-15/f3_latency.png](flight_log_152_2026-11-11-09-51-15/f3_latency.png), [flight_log_152_2026-11-11-09-51-15/f4_position_difference.png](flight_log_152_2026-11-11-09-51-15/f4_position_difference.png), [flight_log_152_2026-11-11-09-51-15/f5_link_rate.png](flight_log_152_2026-11-11-09-51-15/f5_link_rate.png), [flight_log_152_2026-11-11-09-51-15/f6_radio_signal.png](flight_log_152_2026-11-11-09-51-15/f6_radio_signal.png), [flight_log_152_2026-11-11-09-51-15/f7_latency_vs_distance.png](flight_log_152_2026-11-11-09-51-15/f7_latency_vs_distance.png), [flight_log_152_2026-11-11-09-51-15/f8_corruption_vs_distance.png](flight_log_152_2026-11-11-09-51-15/f8_corruption_vs_distance.png), [flight_log_152_2026-11-11-09-51-15/f9_update_intervals.png](flight_log_152_2026-11-11-09-51-15/f9_update_intervals.png), [flight_log_152_2026-11-11-09-51-15/f10_ocs_heartbeats.png](flight_log_152_2026-11-11-09-51-15/f10_ocs_heartbeats.png), [competition_overview.png](competition_overview.png), [competition_timeline.png](competition_timeline.png), [update_intervals.png](update_intervals.png)

Phase rule: each session and flight counts in exactly one phase. Phase 2 = flight with no OCS running; phase 3 = bench with the OCS running; phase 4a = flight with the local OCS on the ground laptop; phase 4b = competition flight with the USV team's OCS.
Airborne rule (phases 2 and 4a): median throttle >= 20 % while relative altitude >= 1.0 m. Armed segments that fail it are ground tests, listed in their own section; a ground-GUI session counts as a flight session only if it contains an airborne segment.

## Phase 2 - flight, UAV -> ground

Sessions: 0. Flights: 7.

| Metric | Value |
|---|---|
| Flights (airborne armed segments >= 5 s) | 7 |
| Total armed time (s) | 580.1 |
| UAV messages / s (mean of flights) | 9.84 |
| PX4 seq-gap loss %, median of flights (includes rate limiting) | 88.2 |
| Seabird status msgs received | 0 |
| Seabird seq-gap loss % (median of flights) |  |
| Position updates / s (median of flights) | 0.994 |
| Position update interval, median / max of flights (s) | 1.001 / 1.992 |
| PX4 heartbeat gap max (s) | 2.462 |
| Longest silence, any UAV message (s) | 0.84 |

Per flight:

| tlog | armed at (UTC) | dur s | msgs/s | pos upd Hz | pos gap max s | PX4 loss % | Seabird loss % | HB gap max s | OCS HB in flight | OCS HB gap max s | competition run |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 2026-11-09 10-32-37.tlog | 2026-11-08 23:57:21Z | 72.2 | 9.91 | 0.984 | 1.992 | 88.1 |  | 1.277 |  |  |  |
| 2026-11-09 10-32-37.tlog | 2026-11-09 00:09:42Z | 57.1 | 9.72 | 0.981 | 1.392 | 88.18 |  | 1.255 |  |  |  |
| 2026-11-09 10-32-37.tlog | 2026-11-09 00:11:57Z | 146.4 | 9.74 | 0.997 | 1.398 | 88.2 |  | 1.478 |  |  |  |
| 2026-11-09 10-32-37.tlog | 2026-11-09 00:15:32Z | 25.2 | 9.82 | 0.954 | 1.405 | 88.15 |  | 1.279 |  |  |  |
| 2026-11-09 10-32-37.tlog | 2026-11-09 00:22:31Z | 124.5 | 9.82 | 1.004 | 1.21 | 88.44 |  | 2.462 |  |  |  |
| 2026-11-09 10-32-37.tlog | 2026-11-09 00:27:30Z | 73.4 | 9.9 | 0.994 | 1.606 | 88.21 |  | 1.518 |  |  |  |
| 2026-11-09 11-41-08.tlog | 2026-11-09 00:56:31Z | 81.3 | 9.94 | 0.996 | 1.405 | 88.25 |  | 1.439 |  |  |  |


Router, phase 2 flight sessions:

| Metric | Value |
|---|---|
| Router time logged (s) | 0 |
| Frames received / s |  |
| Seq-gap loss % (all PX4 traffic, includes onboard rate limiting) |  |
| Corrupted bytes |  |
| 5 s intervals with no frames after first contact (includes drone powered off) |  |
| Frames via ELRS / WiFi | None / None |
| Cross-link duplicates removed |  |
| Uplink switches ELRS<->WiFi |  |


Ground bridge heartbeat gaps (flight sessions, whole session incl. drone powered off/rebooting): 0 recovered, longest None s. In-flight gaps are the 'HB gap max' column above.


### Phase 2 flight: onboard log vs ground tlog (`log_115_2026-10-28-15-02-30.ulg` vs `2026-10-28 15-07-59.tlog`, armed 2026-10-28 18:59:54Z)

| Metric | Value |
|---|---|
| Armed time (onboard) s | 155.2 |
| Onboard position estimates logged in that time | 777 |
| Positions received at ground | 776 |
| Received rate Hz | 5.0 |
| Send interval median / p95 / max s (onboard clock) | 0.2 / 0.21 / 0.21 |
| Updates missing (gaps longer than the median interval) | 0 |
| Delivery % of updates sent | 100.0 |
| Horizontal diff median / p95 / max m | 0.033 / 0.101 / 0.171 |
| Altitude diff median / max m | 0.005 / 0.28 |
| Nearest onboard sample within (median / max ms) | 80.0 / 100.0 |
| Latency min / median / p95 / max s | 0.102 / 0.16 / 0.245 / 0.359 |
| Whole-hour offset removed from onboard GPS time | -5 h |


Notes: positions are matched on `time_boot_ms`, the same clock as the onboard log, so each received message is compared with the drone's own estimate at that moment. The onboard log stores the estimate only at about 5 Hz, so the nearest sample can be up to ~100 ms away and the differences above are an upper bound. Latency is ground arrival time minus onboard GPS time after removing a whole-hour clock offset; it assumes the ground clock was accurate. Delivery counts missing updates against the drone's own median send interval (about 1 s over the rate-limited ELRS bridge, 0.2 s at full rate), not against the 5 Hz onboard log.


## Phase 3 - bench, UAV -> ground -> OCS/USV

Sessions: 38.

| Metric | Value |
|---|---|
| Status heartbeats to RoboCommand | 69830 |
| Heartbeat rate Hz (median of sessions) | 1.804 |
| Heartbeat gap p95 / max (s) | 1.56 / 208.793 |
| Heartbeat gaps > 2 s | 626 |
| Heartbeat gap p95 / max, excluding stale-suppressed periods, OCS restarts and no UAV input (s) | 1.56 / 16.16 |
| Heartbeat gaps > 2 s, excluding stale-suppressed periods, OCS restarts and no UAV input | 451 |
| Heartbeats suppressed as stale | 1425 |
| Heartbeats with NaN fields | 366 |
| MQTT (re)connects | 75 |
| RunStart received from RoboCommand | 52 |
| RunStart relayed to UAV / acknowledged | 46 / 38 (82.6 %) |
| Restart requests / acknowledged | 22 / 21 |
| Geofence uploads / accepted / VALID / FAILED | 83 / 80 / 53 / 20 |
| RunDeclarations sent / blocked | 87 / 19 |
| SafePassage reports forwarded to RoboCommand + USV | 15 |
| Task commands forwarded to USV | 0 |
| OCS runs (restarts split at > 300 s silence) | 52 |
| OCS ERROR lines | 20 |
| OCS tracebacks: total / at shutdown (MQTT on_disconnect signature bug) | 73 / 70 |
| Broker client connects / disconnects / timeouts | 18 / 15 / 0 |

| Round trip | requests | matched | min s | median s | p95 s | max s |
|---|---|---|---|---|---|---|
| Restart (ground->UAV->ACK at QGC, 1 s resolution) | 22 | 16 | 8.0 | 14.95 | 43.2 | 43.2 |
| RunStart (RoboCommand->OCS->UAV->ACK at QGC) | 52 | 21 | 0.034 | 0.312 | 10.34 | 273.993 |


## Phase 4a - flight, UAV -> ground -> local OCS (laptop)

Laptop sessions with the OCS running: 3. Flights: 3.

### Flights

| Metric | Value |
|---|---|
| Flights (airborne armed segments >= 5 s) | 3 |
| Total armed time (s) | 118.2 |
| UAV messages / s (mean of flights) | 9.84 |
| PX4 seq-gap loss %, median of flights (includes rate limiting) | 88.29 |
| Seabird status msgs received | 30 |
| Seabird seq-gap loss % (median of flights) | 11.11 |
| Position updates / s (median of flights) | 0.942 |
| Position update interval, median / max of flights (s) | 1.001 / 8.601 |
| PX4 heartbeat gap max (s) | 9.423 |
| Longest silence, any UAV message (s) | 1.55 |

Per flight:

| tlog | armed at (UTC) | dur s | msgs/s | pos upd Hz | pos gap max s | PX4 loss % | Seabird loss % | HB gap max s | OCS HB in flight | OCS HB gap max s | competition run |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 2026-11-10 12-34-16.tlog | 2026-11-10 00:15:57Z | 38.9 | 10.4 | 1.004 | 1.215 | 87.7 |  | 1.35 | 0 |  |  |
| 2026-11-13 09-03-48.tlog | 2026-11-13 00:38:04Z | 18.1 | 10.64 | 0.942 | 1.203 | 88.29 | 0.0 | 1.165 | 35 | 0.791 |  |
| 2026-11-13 09-03-48.tlog | 2026-11-13 00:56:36Z | 61.2 | 8.49 | 0.866 | 8.601 | 91.36 | 22.22 | 9.423 | 121 | 1.159 |  |

### OCS, laptop sessions

| Metric | Value |
|---|---|
| Status heartbeats to RoboCommand | 7138 |
| Heartbeat rate Hz (median of sessions) | 1.834 |
| Heartbeat gap p95 / max (s) | 0.698 / 236.198 |
| Heartbeat gaps > 2 s | 60 |
| Heartbeat gap p95 / max, excluding stale-suppressed periods, OCS restarts and no UAV input (s) | 0.696 / 7.486 |
| Heartbeat gaps > 2 s, excluding stale-suppressed periods, OCS restarts and no UAV input | 40 |
| Heartbeats suppressed as stale | 35 |
| Heartbeats with NaN fields | 0 |
| MQTT (re)connects | 11 |
| RunStart received from RoboCommand | 9 |
| RunStart relayed to UAV / acknowledged | 8 / 8 (100.0 %) |
| Restart requests / acknowledged | 6 / 6 |
| Geofence uploads / accepted / VALID / FAILED | 9 / 7 / 6 / 2 |
| RunDeclarations sent / blocked | 12 / 5 |
| SafePassage reports forwarded to RoboCommand + USV | 0 |
| Task commands forwarded to USV | 0 |
| OCS runs (restarts split at > 300 s silence) | 4 |
| OCS ERROR lines | 5 |
| OCS tracebacks: total / at shutdown (MQTT on_disconnect signature bug) | 11 / 10 |
| Broker client connects / disconnects / timeouts | 12 / 6 / 0 |

| Round trip | requests | matched | min s | median s | p95 s | max s |
|---|---|---|---|---|---|---|
| Restart (ground->UAV->ACK at QGC, 1 s resolution) | 6 | 5 | 9.6 | 18.8 | 22.2 | 22.2 |
| RunStart (RoboCommand->OCS->UAV->ACK at QGC) | 9 | 5 | 0.289 | 0.915 | 2.667 | 2.667 |


## Phase 4b - flight, UAV -> ground -> USV team OCS (competition)

Flights: 3. OCS columns are n/a where the package has no OCS log for that night.

### Flights

| Metric | Value |
|---|---|
| Flights (airborne armed segments >= 5 s) | 3 |
| Total armed time (s) | 181.1 |
| UAV messages / s (mean of flights) | 6.52 |
| PX4 seq-gap loss %, median of flights (includes rate limiting) | 92.6 |
| Seabird status msgs received | 66 |
| Seabird seq-gap loss % (median of flights) | 29.41 |
| Position updates / s (median of flights) | 0.55 |
| Position update interval, median / max of flights (s) | 1.004 / 21.004 |
| PX4 heartbeat gap max (s) | 5.616 |
| Longest silence, any UAV message (s) | 3.66 |

Per flight:

| tlog | armed at (UTC) | dur s | msgs/s | pos upd Hz | pos gap max s | PX4 loss % | Seabird loss % | HB gap max s | OCS HB in flight | OCS HB gap max s | competition run |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 2026-11-11 11-07-41.tlog | 2026-11-11 01:49:32Z | 104.1 | 10.13 | 0.97 | 2.2 | 88.26 | 1.92 | 1.961 | 208 | 0.506 | flight_2026-11-11_run2 |
| 2026-11-13 11-53-45.tlog | 2026-11-13 03:18:38Z | 42.5 | 2.73 | 0.212 | 21.004 | 94.28 | 78.57 | 5.616 | 77 | 1.501 | flight_2026-11-13_runs2-3-4 |
| 2026-11-13 11-53-45.tlog | 2026-11-13 03:33:36Z | 34.5 | 6.69 | 0.55 | 5.011 | 92.6 | 29.41 | 3.518 | 67 | 1.499 | flight_2026-11-13_runs2-3-4 |


### Phase 4b competition runs alongside the USV (log package `drone_log_package_20261117`)

Source: per-message router CSVs (UTC epoch arrival times), OCS log, ground.log, QGC tlogs. Airborne = GLOBAL_POSITION_INT relative altitude > 1.0 m.


Extra OCS log `20261113T031558Z_rc_boat/ocs.log` (2026-11-13 03:16:08Z to 03:36:28Z) attached to run `flight_2026-11-13_runs2-3-4` by time overlap.


USV status in `flight_2026-11-11_run2` OCS log (TeensyStatus samples): USV1 auto=2446, USV1 manual=9578, USV1 manual +kill=4417


USV status in `flight_2026-11-13_runs2-3-4` OCS log (TeensyStatus samples): USV1 auto=4042, USV1 auto +kill=112, USV1 manual=7530, USV1 manual +kill=517


#### UAV -> ground link (per-message router CSV)

| run | segment | from (UTC) | dur s | msgs/s | bad /100 good | PX4 seq loss % | Seabird loss % | HB Hz | HB gap max s | longest silence s |
|---|---|---|---|---|---|---|---|---|---|---|
| flight_2026-11-11_run2 | whole log | 00:48:16Z | 5266.4 | 2.99 | 0.51 | 87.78 | 0.47 | 0.992 | 2.448 | 2566.455 |
| flight_2026-11-11_run2 | on ground (outside airborne) | 00:48:16Z | 5169.8 | 2.83 | 0.48 | 87.75 | 9.25 | 0.921 | 98.338 |  |
| flight_2026-11-11_run2 | airborne 1 (93 alt samples) | 01:49:39Z | 96.6 | 11.74 | 0.97 | 88.25 | 0.0 | 0.995 | 1.96 | 0.473 |
| flight_2026-11-13_runs2-3-4 | whole log | 03:03:16Z | 1854.2 | 10.27 | 14.99 | 89.53 | 20.75 | 0.763 | 142.316 | 116.974 |
| flight_2026-11-13_runs2-3-4 | on ground (outside airborne) | 03:03:16Z | 1793.4 | 10.32 | 14.18 | 89.42 | 20.2 | 0.754 | 142.316 |  |
| flight_2026-11-13_runs2-3-4 | airborne 1 (8 alt samples) | 03:18:44Z | 32.7 | 7.77 | 71.26 | 93.95 | 33.33 | 0.466 | 4.735 | 1.188 |
| flight_2026-11-13_runs2-3-4 | airborne 2 (1 alt samples) | 03:28:19Z | 2.0 | 14.5 | 3.45 | 87.78 |  | 2.046 | 0.489 | 0.367 |
| flight_2026-11-13_runs2-3-4 | airborne 3 (5 alt samples) | 03:33:43Z | 26.1 | 9.74 | 19.29 | 93.49 | 35.71 | 0.756 | 3.518 | 1.411 |
| other_drone_sessions_20261113/20261113T022946Z | whole log | 02:30:00Z | 251.6 | 9.92 | 0.04 | 84.25 |  | 0.785 | 48.273 | 47.497 |
| other_drone_sessions_20261113/20261113T022946Z | on ground (outside airborne) | 02:30:00Z | 249.6 | 9.91 | 0.04 | 84.07 |  | 0.776 | 48.273 |  |
| other_drone_sessions_20261113/20261113T022946Z | airborne 1 (1 alt samples) | 02:32:04Z | 2.0 | 12.0 | 0.0 | 87.5 |  | 1.001 | 0.999 | 0.399 |


Command path from ground.log (counts only, no timestamps):

| run | RunStart relayed | acked | never acked | max sends w/o ack | link gaps recovered | longest gap s | beacons |
|---|---|---|---|---|---|---|---|
| flight_2026-11-11_run2 | 2 | 1 | 5 | 1575 | 0 | 0 | 0 |
| flight_2026-11-13_runs2-3-4 | 4 | 2 | 1,4 | 7260 | 12 | 23283.0 | 0 |
| other_drone_sessions_20261113/20261113T022946Z | 0 | 0 |  | 0 | 0 | 0 | 0 |


#### OCS to RoboCommand, UAV and USV together

| run | vehicle | scope | heartbeats | Hz | gap p95 s | gap max s | gaps > 2 s | stale suppressed |
|---|---|---|---|---|---|---|---|---|
| flight_2026-11-11_run2 | UAV1 | whole log | 3326 | 1.998 | 0.501 | 2.001 | 1 | 3 |
| flight_2026-11-11_run2 | UAV1 | UAV airborne 1 | 194 | 2.0 | 0.501 | 0.506 | 0 |  |
| flight_2026-11-11_run2 | USV1 | whole log | 3289 | 1.976 | 0.501 | 20.499 | 1 | 40 |
| flight_2026-11-11_run2 | USV1 | UAV airborne 1 | 194 | 2.0 | 0.501 | 0.503 | 0 |  |
| flight_2026-11-13_runs2-3-4 | UAV1 | whole log | 2407 | 1.973 | 0.501 | 1.501 | 0 | 23 |
| flight_2026-11-13_runs2-3-4 | UAV1 | UAV airborne 1 | 60 | 1.815 | 1.0 | 1.501 | 0 |  |
| flight_2026-11-13_runs2-3-4 | UAV1 | UAV airborne 2 | 4 | 2.0 | 0.501 | 0.501 | 0 |  |
| flight_2026-11-13_runs2-3-4 | UAV1 | UAV airborne 3 | 50 | 1.922 | 0.501 | 1.499 | 0 |  |
| flight_2026-11-13_runs2-3-4 | USV1 | whole log | 2430 | 1.992 | 0.501 | 1.193 | 0 | 0 |
| flight_2026-11-13_runs2-3-4 | USV1 | UAV airborne 1 | 66 | 2.0 | 0.501 | 0.954 | 0 |  |
| flight_2026-11-13_runs2-3-4 | USV1 | UAV airborne 2 | 4 | 2.0 | 0.5 | 0.5 | 0 |  |
| flight_2026-11-13_runs2-3-4 | USV1 | UAV airborne 3 | 52 | 2.0 | 0.501 | 0.996 | 0 |  |


Command latency:

| run | path | id | sent (UTC) | targets | latency s |
|---|---|---|---|---|---|
| flight_2026-11-11_run2 | RoboCommand run_start -> forwarded to vehicles | 1 | 2026-11-11 01:49:31Z | USV1,UAV1 | 0.001 |
| flight_2026-11-11_run2 | RunStart OCS -> UAV -> ACK at ground | 2 | 2026-11-11 01:49:31Z | UAV1 | 0.623 |
| flight_2026-11-13_runs2-3-4 | RoboCommand run_start -> forwarded to vehicles | 1 | 2026-11-13 03:18:33Z | USV1,UAV1 | 0.001 |
| flight_2026-11-13_runs2-3-4 | RoboCommand run_start -> forwarded to vehicles | 313 | 2026-11-13 03:33:09Z | USV1,UAV1 | 0.0012 |
| flight_2026-11-13_runs2-3-4 | RunStart OCS -> UAV -> ACK at ground | 2 | 2026-11-13 03:18:33Z | UAV1 | 1.142 |
| flight_2026-11-13_runs2-3-4 | RunStart OCS -> UAV -> ACK at ground | 3 | 2026-11-13 03:33:09Z | UAV1 | 0.346 |


Package caveats: no beacon messages were sent in these flights (ground counted 0); the SafePassage reports in the
OCS log came from the USV. No onboard .ulg, so latency is measured at the ground (round trip / forwarding only).
The 11-13 runs include the crash flight. Router CSV and OCS ran on the same laptop clock.


### Phase 4b competition flight: onboard log vs ground tlog (`log_152_2026-11-11-09-51-15.ulg` vs `uav1_20261111_from_router_csv.tlog`, armed 2026-11-11 01:49:31Z)

| Metric | Value |
|---|---|
| Armed time (onboard) s | 102.9 |
| Onboard position estimates logged in that time | 515 |
| Positions received at ground | 101 |
| Received rate Hz | 0.98 |
| Send interval median / p95 / max s (onboard clock) | 1.0 / 1.21 / 2.2 |
| Updates missing (gaps longer than the median interval) | 2 |
| Delivery % of updates sent | 98.1 |
| Horizontal diff median / p95 / max m | 0.035 / 0.125 / 0.188 |
| Altitude diff median / max m | 0.005 / 0.281 |
| Nearest onboard sample within (median / max ms) | 83.0 / 95.0 |
| Latency min / median / p95 / max s | 0.226 / 0.478 / 0.811 / 0.972 |
| Whole-hour offset removed from onboard GPS time | -5 h |


Notes: positions are matched on `time_boot_ms`, the same clock as the onboard log, so each received message is compared with the drone's own estimate at that moment. The onboard log stores the estimate only at about 5 Hz, so the nearest sample can be up to ~100 ms away and the differences above are an upper bound. Latency is ground arrival time minus onboard GPS time after removing a whole-hour clock offset; it assumes the ground clock was accurate. Delivery counts missing updates against the drone's own median send interval (about 1 s over the rate-limited ELRS bridge, 0.2 s at full rate), not against the 5 Hz onboard log.


## Armed ground tests (not flown, not in any phase)

Segments: 18, total armed time 320.8 s.

| tlog | armed at (UTC) | dur s | max rel alt m | median throttle while >= 1 m % | msgs/s | pos upd Hz | session |
|---|---|---|---|---|---|---|---|
| 2026-11-09 11-41-08.tlog | 2026-11-09 00:56:07Z | 10.0 | 0.0 |  | 9.52 | 0.902 |  |
| 2026-11-09 11-41-08.tlog | 2026-11-09 01:37:10Z | 7.3 | -0.0 |  | 100.08 | 6.846 | 20261109_090936 |
| 2026-11-09 18-09-55.tlog | 2026-11-09 06:50:38Z | 20.0 | 0.7 |  | 9.81 | 1.001 | 20261109_120418 |
| 2026-11-09 18-09-55.tlog | 2026-11-09 06:55:44Z | 20.1 | 0.5 |  | 9.77 | 0.997 | 20261109_120418 |
| 2026-11-09 18-09-55.tlog | 2026-11-09 07:12:33Z | 13.0 | 0.3 |  | 9.82 | 0.998 | 20261109_161751 |
| 2026-11-10 09-09-21.tlog | 2026-11-09 23:08:53Z | 6.0 | 1.3 | 0 | 10.61 | 0.995 |  |
| 2026-11-10 12-34-16.tlog | 2026-11-09 23:44:19Z | 20.0 | 1.5 | 0 | 9.81 | 1.001 | 20261110_085414 |
| 2026-11-10 12-34-16.tlog | 2026-11-10 02:11:49Z | 9.0 | 0.0 |  | 10.52 | 0.997 | 20261110_085414 |
| 2026-11-11 10-24-53.tlog | 2026-11-10 03:48:23Z | 17.0 | 0.4 |  | 10.66 | 1.001 |  |
| 2026-11-11 10-24-53.tlog | 2026-11-10 03:51:52Z | 28.0 | 0.7 |  | 10.45 | 0.998 |  |
| 2026-11-12 11-25-58.tlog | 2026-11-12 02:55:08Z | 35.1 | 8.0 | 4 | 9.88 | 0.997 | 20261112_102627 |
| 2026-11-12 12-19-10.tlog | 2026-11-12 04:10:13Z | 11.9 | -0.2 |  | 10.81 | 0.922 | 20261112_120435 |
| 2026-11-12 16-29-48.tlog | 2026-11-12 08:16:36Z | 20.0 | 0.1 |  | 76.92 | 5.008 | 20261112_160837 |
| 2026-11-12 16-29-48.tlog | 2026-11-12 08:26:11Z | 13.3 | 0.4 |  | 133.12 | 4.902 | 20261112_162217 |
| 2026-11-12 16-29-48.tlog | 2026-11-12 08:29:09Z | 27.0 | 0.1 |  | 134.73 | 5.009 | 20261112_162217 |
| 2026-11-12 17-47-21.tlog | 2026-11-12 08:43:42Z | 10.0 | 1.2 | 0.0 | 137.63 | 5.016 | 20261112_163731 |
| 2026-11-12 17-47-21.tlog | 2026-11-12 08:59:31Z | 23.0 | 2.2 | 16 | 76.57 | 5.0 | 20261112_163731 |
| 2026-11-13 10-08-18.tlog | 2026-11-13 01:57:45Z | 30.1 | 2.4 | 6 | 10.55 | 0.965 | 20261113_095619 |


## Limitations

- No beacon messages were sent in flight; phases 2, 4a and 4b measure the link and status/command traffic, not beacon delivery.
- The USV's own receipt is not logged here; measurements stop at the OCS output to RoboCommand MQTT / USV guidance topics.
- Over ELRS the UAV rate-limits PX4 telemetry on purpose, so PX4 sequence-gap "loss" mixes intentional drops with radio loss.
  Seabird component messages (191/192) are the better radio-loss indicator.
- Round-trip times compare OCS timestamps (WSL clock) with QGC tlog arrival times (Windows clock); they assume the clocks agree.
  Restart round trips have 1 s resolution (the request id is HHMMSS).
- tlogs exist only while QGC was running; tlogs larger than --max-tlog-mb were skipped: none
