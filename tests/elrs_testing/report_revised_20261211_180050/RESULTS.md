# Revised results: UAV-to-ground ROS2-MAVLink communication over ExpressLRS

Generated 2026-12-11 18:01 by `tests/elrs_testing/revised_comm_analysis.py` from `tests/elrs_testing/data/`.
Definitions, inputs, assumptions and limitations: [METHODOLOGY.md](METHODOLOGY.md). Per-test, per-flight and
per-message values: `supplemental/`.

**Measured** = computed from timestamps on a single clock or from message counts with a known source.
**Estimated** = depends on cross-machine clock alignment or on an inferred source count. **N/A** = not calculable
from the available data.

## Experiment 1: Bench beacon communication

### Table 1. Bench beacon communication performance

| Metric | Original bridge | Updated bridge |
|---|---|---|
| Number of tests | 7 | 4 |
| Published messages | 700 | 400 |
| Received messages (unique, decoded) | 526 | 398 |
| Data integrity (%) | 100.0 | 100.0 |
| Message delivery rate (%) | 75.1 | 99.5 |
| Median latency (s), estimated | 1.69 | 0.74 |
| 95th percentile latency (s), estimated | 2.39 | 2.35 |
| Latency samples (matched messages) | 526 | 394 |
| Effective update frequency (Hz) | 0.438 | 0.398 |
| Normalized update frequency (%) | 75.1 | 99.5 |
| Median inter-arrival time (s) | 2.07 | 1.15 |
| 95th percentile inter-arrival time (s) | 4.43 | 4.35 |
| Longest communication gap (s) | 20.9 | 4.5 |

Latency is **estimated**: publish and decode timestamps come from different, unsynchronized machines
(see "Clock check" below). 4 latency samples are excluded (test 11,
`tracking_id` 81–84): an ~11 s ground-computer pause, during which the router received no data and then a burst
holding the full 11 s of telemetry, and the decoder clock fell ~10 s further behind the router clock. These beacons
were delivered and still count in delivery, integrity and update frequency. The
5 inter-arrival intervals that start or end at these beacons are also
excluded from inter-arrival times and the longest gap (test 11 longest gap with them:
12.6 s on the decoder clock,
~13.7 s on the router clock).

### Delivery at each pipeline stage

| Stage (cumulative, % of published) | Original bridge | Updated bridge |
|---|---|---|
| UAV MAVLink bridge log | 100.0 (6 tests) | 100.0 (4 tests) |
| Ground MAVLink router log | 75.6 | 99.5 |
| Ground decoder output (end-to-end) | 75.1 | 99.5 |

The UAV bridge log has no entry for the first two beacons (`tracking_id` 0 and 1) of tests 4, 6 and 8. They are
**assumed** to have reached the bridge (an error in the log) and are counted at the UAV bridge stage
(6 beacons). They did not reach the ground router or decoder, so they count
as lost between the UAV bridge and the ground router; no other metric is affected.

### Per test (supplemental)

| Test | Bridge | Configured Hz | Copies | Published | Received | Integrity % | MDR % | Median est. latency s | Effective Hz | Normalized % | Longest gap s | Normalized gap (periods) | Negative cross-clock delays |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| test1 | Original | 1.0 | 1 | 100 | 37 | 100.0 | 37.0 | 1.79 | 0.370 | 37.0 | 18.9 | 18.9 | 21 |
| test2 | Original | 1.0 | 1 | 100 | 29 | 100.0 | 29.0 | 1.79 | 0.290 | 29.0 | 20.9 | 20.9 | 18 |
| test3 | Original | 1.0 | 1 | 100 | 81 | 100.0 | 81.0 | 1.75 | 0.810 | 81.0 | 3.1 | 3.1 | 47 |
| test4 | Original | 1.0 | 1 | 100 | 88 | 100.0 | 88.0 | 1.56 | 0.880 | 88.0 | 5.6 | 5.6 | 52 |
| test5 | Original | 0.5 | 1 | 100 | 93 | 100.0 | 93.0 | 1.58 | 0.465 | 93.0 | 6.5 | 3.2 | 54 |
| test6 | Original | 0.5 | 2 | 100 | 98 | 100.0 | 98.0 | 1.68 | 0.490 | 98.0 | 2.9 | 1.5 | 53 |
| test7 | Original | 0.25 | 2 | 100 | 100 | 100.0 | 100.0 | 1.71 | 0.250 | 100.0 | 4.9 | 1.2 | 55 |
| test8 | Updated | 1.0 | 2 | 100 | 98 | 100.0 | 98.0 | 0.06 | 0.980 | 98.0 | 1.2 | 1.2 | 98 |
| test9 | Updated | 0.25 | 2 | 100 | 100 | 100.0 | 100.0 | 0.65 | 0.250 | 100.0 | 4.4 | 1.1 | 99 |
| test10 | Updated | 1.0 | 2 | 100 | 100 | 100.0 | 100.0 | 1.30 | 1.000 | 100.0 | 1.1 | 1.1 | 100 |
| test11 | Updated | 0.25 | 2 | 100 | 100 | 100.0 | 100.0 | 1.24 | 0.250 | 100.0 | 4.5 | 1.1 | 96 |

Normalized gap = longest gap × configured publish rate, i.e. the longest gap in publish periods (1.0 = no missed
update; about n + 1 = n consecutive updates missing).

### Clock check (supplemental)

Median stage delays. Only the UAV bridge hop is on a single clock. Negative values in cross-clock columns can only
come from clock offset.

| Test | UAV bridge hop (s), same clock | UAV→router (s), cross-clock | Router→decoder (s), cross-clock | End-to-end (s), cross-clock | Minimum end-to-end (s) |
|---|---|---|---|---|---|
| test1 | 0.010 | 1.83 | -0.09 | 1.79 | 1.12 |
| test2 | 0.011 | 1.89 | -0.13 | 1.79 | 1.05 |
| test3 | 0.010 | 1.81 | -0.10 | 1.75 | 0.95 |
| test4 | 0.011 | 1.72 | -0.11 | 1.56 | 0.75 |
| test5 | N/A | 1.73 | -0.10 | 1.58 | 0.82 |
| test6 | 0.005 | 1.74 | -0.07 | 1.68 | 0.91 |
| test7 | 0.011 | 1.73 | -0.06 | 1.71 | 0.74 |
| test8 | 0.007 | 2.55 | -2.50 | 0.06 | 0.02 |
| test9 | 0.008 | 2.55 | -1.93 | 0.65 | 0.04 |
| test10 | 0.007 | 2.60 | -1.31 | 1.30 | 0.13 |
| test11 | 0.007 | 2.59 | -1.35 | 1.24 | 0.08 |

## Experiment 2: Operational flight telemetry (GLOBAL_POSITION_INT, UAV to ground station)

### Table 2. Operational flight telemetry performance

| Metric | Developmental (1 Hz) | Developmental (5 Hz) | Competition |
|---|---|---|---|
| Number of flights | 10 | 1 | 3 |
| Total airborne duration (s) | 563.2 | 147.4 | 152.3 |
| Configured position rate(s) (Hz) | 1 | 5 | 1 |
| Unique received position messages | 560 | 737 | 114 |
| Effective update frequency (Hz) | 0.994 | 5.000 | 0.748 |
| Normalized update frequency (%) | 99.4 | 100.0 | 74.8 |
| Median inter-arrival time (s) | 1.00 | 0.21 | 1.02 |
| 95th percentile inter-arrival time (s) | 1.07 | 0.30 | 2.65 |
| Longest communication gap (s) | 2.2 | 0.4 | 20.5 |

Normalized update frequency uses each flight's configured rate (inferred from the drone's send clock). It is not a
message delivery rate: the number of messages the drone actually sent is not known for these flights.

### Per flight (supplemental)

| Category | Airborne window start (UTC) | tlog | OCS (context) | Airborne s | Configured Hz | Unique received | Effective Hz | Normalized % | Median IAT s | p95 IAT s | Longest gap s |
|---|---|---|---|---|---|---|---|---|---|---|---|
| Developmental | 2026-10-28 19:00:03Z | 2026-10-28 15-07-59.tlog | no local OCS log | 147.4 | 5 | 737 | 5.000 | 100.0 | 0.21 | 0.30 | 0.4 |
| Developmental | 2026-11-08 23:57:28Z | 2026-11-09 10-32-37.tlog | no local OCS log | 60.2 | 1 | 59 | 0.981 | 98.1 | 1.00 | 1.06 | 2.0 |
| Developmental | 2026-11-09 00:09:49Z | 2026-11-09 10-32-37.tlog | no local OCS log | 45.1 | 1 | 45 | 0.998 | 99.8 | 1.00 | 1.03 | 1.0 |
| Developmental | 2026-11-09 00:12:17Z | 2026-11-09 10-32-37.tlog | no local OCS log | 119.3 | 1 | 119 | 0.998 | 99.8 | 1.00 | 1.03 | 1.1 |
| Developmental | 2026-11-09 00:15:38Z | 2026-11-09 10-32-37.tlog | no local OCS log | 16.0 | 1 | 16 | 0.999 | 99.9 | 1.00 | 1.09 | 1.1 |
| Developmental | 2026-11-09 00:22:38Z | 2026-11-09 10-32-37.tlog | no local OCS log | 109.2 | 1 | 109 | 0.998 | 99.8 | 1.00 | 1.04 | 1.2 |
| Developmental | 2026-11-09 00:27:38Z | 2026-11-09 10-32-37.tlog | no local OCS log | 65.5 | 1 | 65 | 0.992 | 99.2 | 1.00 | 1.15 | 1.6 |
| Developmental | 2026-11-09 00:56:37Z | 2026-11-09 11-41-08.tlog | no local OCS log | 68.1 | 1 | 68 | 0.998 | 99.8 | 1.00 | 1.05 | 1.2 |
| Developmental | 2026-11-10 00:16:02Z | 2026-11-10 12-34-16.tlog | local OCS running | 25.2 | 1 | 25 | 0.993 | 99.3 | 1.01 | 1.06 | 1.1 |
| Competition | 2026-11-11 01:49:40Z | 2026-11-11 11-07-41.tlog | USV team OCS | 95.6 | 1 | 93 | 0.973 | 97.3 | 1.01 | 1.35 | 2.6 |
| Developmental | 2026-11-13 00:38:12Z | 2026-11-13 09-03-48.tlog | local OCS running | 4.0 | 1 | 4 | 1.001 | 100.1 | 1.01 | 1.15 | 1.2 |
| Developmental | 2026-11-13 00:56:46Z | 2026-11-13 09-03-48.tlog | local OCS running | 50.6 | 1 | 50 | 0.988 | 98.8 | 1.00 | 1.32 | 2.2 |
| Competition | 2026-11-13 03:18:45Z | 2026-11-13 11-53-45.tlog | USV team OCS | 31.7 | 1 | 7 | 0.221 | 22.1 | 2.43 | 16.34 | 20.5 |
| Competition | 2026-11-13 03:33:44Z | 2026-11-13 11-53-45.tlog | USV team OCS | 25.1 | 1 | 14 | 0.558 | 55.8 | 1.62 | 3.52 | 4.4 |

### Table 3. Paired onboard and ground-station analysis

Only flights with both an onboard ULog and a ground log. These metrics were **not** measured on the other flights.

| Flight | Observation (s) | Matched messages | Estimated MDR (%) | Median est. latency (s) | p95 est. latency (s) | Median horizontal discrepancy (m) | p95 horizontal discrepancy (m) |
|---|---|---|---|---|---|---|---|
| 2026-10-28 developmental | 147.4 | 737 | 100.0 (737/737) | 0.160 | 0.237 | 0.033 | 0.102 |
| 2026-11-11 competition | 95.6 | 93 | 97.9 (93/95) | 0.459 | 0.767 | 0.039 | 0.126 |

Delivery rate and latency are **estimated** (see METHODOLOGY.md, Section C). Horizontal discrepancy is agreement
between the onboard position estimate and the received position, not absolute GPS accuracy.

### Table 3a. Paired-flight diagnostics summary

| Flight | Configured Hz | Median position agreement (cm) | p95 position agreement (cm) | Median north / east diff (cm) | Median along-track diff (cm) | Median est. latency (s) | p95 est. latency (s) | Effective Hz | Normalized % | Longest gap (s) |
|---|---|---|---|---|---|---|---|---|---|---|
| 2026-10-28 developmental | 5 | 3.3 | 10.2 | -0.3 / +0.1 | -3.9 | 0.160 | 0.237 | 5.000 | 100.0 | 0.4 |
| 2026-11-11 competition | 1 | 3.9 | 12.6 | -0.3 / -0.8 | -6.2 | 0.459 | 0.767 | 0.973 | 97.3 | 2.6 |

Position agreement = horizontal discrepancy between the received and onboard positions (not GPS accuracy).
Signed differences are received − onboard. Along-track is the component along the UAV's direction of travel
(velocity in the received message; + = received position ahead), computed only above 0.2 m/s:
2026-10-28 developmental: n = 585, 5th–95th percentile -10.1 to -0.3 cm, 97 % negative; 2026-11-11 competition: n = 75, 5th–95th percentile -12.6 to -1.0 cm, 97 % negative.
A consistently negative along-track difference means the received position lags the onboard estimate at the
message's timestamp, consistent with the message carrying a slightly older estimate than its `time_boot_ms`
(inferred; PX4 source not checked). It is a timing offset in the message contents, not a transmission error.
Latency is estimated; update frequency and gap use OCS receive times within the airborne window.

### Table 3 diagnostics (supplemental)

| Flight / ground log | Configured Hz | Min est. latency (s) | Negative latencies | Whole-hour offset removed (h) | Max onboard sample offset (ms) |
|---|---|---|---|---|---|
| 2026-10-28 developmental / 2026-10-28 15-07-59.tlog | 5 | 0.102 | 0 | -5 | 121.7 |
| 2026-11-11 competition / 2026-11-11 11-07-41.tlog | 1 | 0.225 | 0 | -5 | 95.0 |
| 2026-11-11 competition (router arrival) / uav1_20261111_from_router_csv.tlog | 1 | 0.226 | 0 | -5 | 95.0 |

Cross-check: the 2026-11-11 flight measured at the ground router (router-CSV arrival times) instead of QGC gives an estimated MDR of 97.9% and median estimated latency 0.459 s.

### Corrupted router frames during competition flights (supplemental context)

Only the competition package has a per-frame router log; developmental flights have no equivalent, so this is
context, not a compared metric.

| Competition flight (airborne window start, UTC) | Router frames OK | Router frames bad | Bad per 100 good |
|---|---|---|---|
| 2026-11-11 01:49:40Z | 1110 | 10 | 0.9 |
| 2026-11-13 03:18:45Z | 241 | 170 | 70.5 |
| 2026-11-13 03:33:44Z | 241 | 49 | 20.3 |

## Supporting operational communication analysis

Uplink RSSI and distance are **supporting measurements** used to interpret latency, update frequency and
continuity on the two paired flights. They are not primary metrics, and this is not an RF propagation, range,
antenna or link-budget analysis. Sources, direction and alignment: METHODOLOGY.md, Section E.

| Measurement | 2026-10-28 developmental | 2026-11-11 competition |
|---|---|---|
| Messages with estimated latency | 737 | 93 |
| Interruptions (inter-arrival > 2 configured periods) | 0 | 1 |
| Uplink RSSI min / median / max (dBm) | -85 / -65 / -48 | -85 / -78 / -67 |
| Uplink link quality, median (%) | 90 | 83 |
| Horizontal distance from take-off point, median / max (m) | 4.0 / 16.9 | 2.7 / 7.0 |
| Spearman ρ, estimated latency vs uplink RSSI | 0.03 | -0.41 |
| Spearman ρ, estimated latency vs distance | -0.02 | 0.03 |
| Median uplink RSSI, slowest 5 % of messages (dBm) | -63 | -80 |
| Median distance, slowest 5 % of messages (m) | 3.8 | 1.1 |
| Median uplink RSSI during interruptions (dBm) | N/A | -80 |
| Median distance during interruptions (m) | N/A | 3.8 |

N/A = not calculable (for example, no interruptions occurred). A correlation or co-occurrence here does not show
that signal strength or distance caused a latency change or interruption; both also vary with flight phase,
vehicle orientation and other traffic on the link. Uplink RSSI is not a measurement of the downlink that carries
the position telemetry.

## Flight test 1 (2026-10-29): beacons not received at the ground station

During a developmental flight the UAV published 4 beacon detections (3 blue, 1 off; each sent
twice, 8 MEMORY_VECT messages) between 2026-10-29 21:39:56Z and 2026-10-29 21:42:50Z
(UTC). The Windows router was receiving and forwarding UAV telemetry throughout this interval
(3543 complete MAVLink packets, about 17
per second), but logged 0 MEMORY_VECT packets, and the ground decoder logged
0 beacons (delivery 0%). This version of the router log recorded only
complete, valid packets, so it does not show whether the beacon packets were lost or arrived corrupted. The test
predates the 11/02 bridge update, and the result is consistent with the downlink congestion of the original bridge,
but this test alone does not establish the cause. It is reported for completeness and is not included in the
Experiment 1 metrics. Data: `tests/elrs_testing/flight_test1/`; values: `supplemental/flight_test1_summary.csv`.

### Table 4. Flight test 1 beacon delivery by pipeline stage

| Stage | Beacon detections | MEMORY_VECT messages |
|---|---|---|
| Published by UAV bridge | 4 | 8 |
| Received at ground router | 0 | 0 |
| Decoded at ground station | 0 | N/A |
| UAV telemetry forwarded by router in same interval | N/A | 3543 packets (~17/s) |

## Figures

1. `fig1_stage_delivery_rate.png`: cumulative delivery rate at each bench pipeline stage, original vs updated bridge.
   Pooled over tests; the bridge stage excludes test 5 (no bridge log); duplicate copies are not counted.
2. `fig2_latency_cdf_estimated.png`: estimated bench latency distribution (CDF), original vs updated bridge.
   Publish (UAV) and decode (WSL) clocks are unsynchronized, so curve differences may partly reflect clock offset.
3. `fig3_update_frequency.png`: normalized and effective update frequency per bench test. Dashed line = configured
   rate.
4. `fig4_flight_interarrival_representative.png`: position-message inter-arrival times (OCS receive times of unique
   GLOBAL_POSITION_INT), representative developmental and competition flights. Dashed line = configured send period.
5. `fig5_flight_interarrival_longest_gap.png` (if present): the flight with the longest communication gap.
6. `fig6_operational_<date>.png`: per paired flight, estimated latency over time, uplink RSSI over time, estimated
   latency vs horizontal distance from the take-off point, and position inter-arrival over time (supporting). RSSI
   is uplink (ground → UAV); distance is horizontal from the take-off point; grey bands = inter-arrival > 2 configured
   periods; dashed lines = median latency / configured send period. Co-occurrence does not establish cause.
7. `fig7_position_discrepancy_paired.png`: horizontal discrepancy between received and onboard positions for the
   paired flights (distribution and over the airborne window). Agreement, not GPS accuracy; the residual mainly
   reflects the ULOG sampling offset (up to ~0.1 s).
8. `fig8_signed_position_difference_paired.png`: signed received − onboard position difference for the paired
   flights: north/east components (scatter) and along-track component (CDF; + = received position ahead in the
   direction of travel, computed above 0.2 m/s).
