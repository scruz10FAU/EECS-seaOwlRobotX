# Methodology

## A. Scope

The analysis evaluates the UAV-to-ground segment of the communication pipeline: ROS2 beacon publisher (UAV) →
MAVLink bridge (UAV) → ExpressLRS radio link → MAVLink router (ground, Windows) → beacon decoder (ground, WSL).
Experiment 1 evaluates beacon messages on the bench. Experiment 2 evaluates standard MAVLink position telemetry
(GLOBAL_POSITION_INT) during flights, as supporting evidence about the radio link; it does **not** validate in-flight
beacon transmission, which was not performed because the UAV was damaged. OCS, command, RoboCommand and USV
performance are outside the scope.

## B. Experiment 1: bench beacon communication

**Inputs** (`data/phase1_bench/`; stage logs matched on `tracking_id`):

- `test1`: source=published_uav.csv, relay=uav_mavlink_relay.csv, router=elrs_to_wsl.csv, ground=wsl_output.csv (messages published at 1 Hz)
- `test2`: source=elrs_uav.csv, relay=published_uav.csv, router=elrs_to_wsl.csv, ground=wsl_output.csv (messages published at 1 Hz, pymavlink used to convert messages on windows before sending to wsl)
- `test3`: source=elrs_uav.csv, relay=published_uav.csv, router=elrs_to_wsl.csv, ground=wsl_output.csv (change attitude frequency on mavlink to 1 Hz)
- `test4`: source=elrs_uav.csv, relay=published_uav.csv, router=elrs_to_wsl.csv, ground=wsl_output.csv (change attitude_quaternion and VFR_HUD frequency to 1 Hz)
- `test5`: source=elrs_uav.csv, router=elrs_to_wsl.csv, ground=wsl_output.csv (publish messages at 0.5 Hz)
- `test6`: source=elrs_uav.csv, relay=published_uav.csv, router=elrs_to_wsl.csv, ground=wsl_output.csv (publish messages at 0.5 Hz and send each message twice - ignore duplicates)
- `test7`: source=elrs_uav.csv, relay=published_uav.csv, router=elrs_to_wsl.csv, ground=wsl_output.csv (publish messages at 0.25 Hz and send each message twice - ignore duplicates)
- `test8`: source=elrs_uav.csv, relay=published_uav.csv, router=elrs_to_wsl.csv, ground=wsl_output.csv (updated mavlink bridge at 1 Hz and send each message twice - ignore duplicates)
- `test9`: source=elrs_uav.csv, relay=published_uav.csv, router=elrs_to_wsl.csv, ground=wsl_output.csv (updated mavlink bridge at 0.25 Hz and send each message twice - ignore duplicates)
- `test10`: source=elrs_uav.csv, relay=published_uav.csv, router=elrs_to_wsl.csv, ground=wsl_output.csv (updated mavlink bridge at 1 Hz and send each message twice and transmit power 50 mW - ignore duplicates)
- `test11`: source=elrs_uav.csv, relay=published_uav.csv, router=elrs_to_wsl.csv, ground=wsl_output.csv (updated mavlink bridge at 0.25 Hz and send each message twice and transmit power 50 mW - ignore duplicates)

Stage logs: source = ROS2 publisher (`topic` column), relay = UAV MAVLink bridge, router = ground MAVLink router
(`elrs_windows_router.py --wsl-log`), ground = decoder output. Test 5 has no bridge log; test 1's router log stores
raw serial chunks, from which CRC-valid beacon frames are recovered.

**Message delivery rate.** MDR = unique beacons reaching a stage ÷ unique beacons published × 100, per stage
(cumulative) and end to end (decoder). A beacon counts once however many copies arrive.

**Data integrity.** For each unique decoded beacon (first decoded row per `tracking_id`): latitude/longitude within
5 cm of the published value (the wire format carries int32 × 1e-7°, about 1.1 cm resolution),
colour equal, blinking status equal. Altitude is published but not carried by the beacon wire format, so it is not
evaluated. Integrity = correct ÷ unique received × 100.

**Latency (estimated).** Decoder receive time (WSL clock) − publish time (UAV clock), for every delivered beacon
(first copy to arrive). The stage delays cross three unsynchronized clocks (UAV, Windows, WSL). The logs show
negative cross-clock delays and test-to-test shifts of the router→decoder delay that move the end-to-end value by
seconds, so absolute latency and the original-vs-updated comparison carry an uncertainty of the order of the
observed offsets (seconds). Only the UAV bridge hop (publish → bridge, same clock) is a directly measured delay.

**Update frequency.** Observation duration = published beacons × configured publish period (from NOTES.md).
Effective frequency = unique received ÷ duration; normalized = effective ÷ configured rate × 100. Because the
duration is defined by the publication schedule, the normalized value equals the delivery rate on the bench; this
is a consequence of the definition, not a separate finding. Groups are pooled: Σ received ÷ Σ duration and
Σ received ÷ Σ (duration × rate).

**Continuity.** Inter-arrival times between consecutive unique beacons at the decoder (decoder clock only),
within each test; never across tests. Median and 95th percentile are taken over all inter-arrivals in the group;
the longest gap is the maximum over tests. No intervals were excluded.

**Conditions that differ between groups** (so differences are not attributed to the bridge alone): publish rate
(1, 0.5, 0.25 Hz), number of copies per beacon (one in tests 1–5, two in tests 6–11), MAVLink telemetry stream
rates (changed in tests 3–4), Windows-side message conversion (test 2), transmit power 50 mW (tests 10–11), and
test date (tests 8–11 were run on a different day from tests 1–7).

## C. Experiment 2: operational flight telemetry

**Inputs:** QGC tlogs in `data/qgc_tlogs/` (7 with airborne flights: `2026-10-28 15-07-59.tlog`, `2026-11-09 10-32-37.tlog`, `2026-11-09 11-41-08.tlog`, `2026-11-10 12-34-16.tlog`, `2026-11-11 11-07-41.tlog`, `2026-11-13 09-03-48.tlog`, `2026-11-13 11-53-45.tlog`);
onboard ULogs `data/onboard_ulogs/log_115_2026-10-28-15-02-30.ulg` and `log_152_2026-11-11-09-51-15.ulg`;
competition run windows and router frames from `data/competition_package/drone_log_package_20261117/`
(router CSVs); local-OCS context from `data/ground_gui_sessions/*/ocs.log`. Each flight is taken from exactly one
QGC tlog, so no flight is counted twice; the package's router CSVs are used only for the competition time windows,
the corrupted-frame context and a cross-check.

**Flights and observation windows.** An armed segment (≥ 5 s) is a flight if the median throttle while the
relative altitude reads ≥ 1 m is at least 20 % (the vehicle hovers at about 27 %); otherwise it is a ground test
and excluded. The observation window runs from the first to the last received position message with relative
altitude ≥ 1 m, which removes take-off preparation and post-landing time. Flights inside a competition
run window are "Competition"; all others are "Developmental". Whether an OCS was running (any local OCS log line
inside the window) is recorded as context only; "no local OCS log" means no OCS log line on this laptop falls
inside the window, not that no OCS was running. For the 2026-11-09 and 2026-11-10 sessions most OCS log lines were
stamped on a clock 2 h ahead of the QGC tlog clock (determined by matching the UAV speed and heading logged by the
OCS against tlog VFR_HUD; best fit −2.00 h); those lines were shifted by −2 h before the comparison.

**Unique messages.** GLOBAL_POSITION_INT from system 1 / component 1, de-duplicated on `time_boot_ms`
(the drone's send timestamp); the first ground arrival of each is used.

**Configured rate.** Inferred per flight from the drone's own send clock: 10th-percentile spacing of consecutive
received `time_boot_ms`, snapped to the nearest of 10, 5, 4, 2, 1, 0.5 Hz. Lost messages only
lengthen spacings, so the short end of the distribution reflects the configured period.

**Update frequency.** Observation duration = window length + one configured send period (n messages span n − 1
periods; as on the bench, each message stands for one period). Effective = unique received ÷ duration; normalized =
unique received ÷ (duration ×
configured rate) × 100, pooled over flights. This is not a delivery rate: the drone's actual send count is unknown
for flights without an onboard log.

**Continuity.** Inter-arrival times of unique messages using QGC reception timestamps, within each flight's window;
never across flights. No gaps inside a window were excluded.

**Paired flights (Table 3).** For 2026-10-28 and 2026-11-11 the received messages are matched to the onboard
`vehicle_global_position` estimate with the nearest timestamp on the same boot clock (`time_boot_ms`, tolerance
150 ms).
- *Estimated MDR:* the onboard log does not record MAVLink transmissions, so the source count is inferred as
  (last − first send time) × configured rate + 1, assuming continuous transmission at the configured rate.
- *Estimated latency:* QGC arrival time (laptop clock) − send time, where send time = `time_boot_ms` converted to UTC
  with the onboard GPS (`time_utc_usec` − boot timestamp, median). The ground and onboard times differ by a whole
  number of hours, which is removed; this does not establish sub-second synchronization of the laptop clock, and the
  conversion also carries the GPS-message timing delay (tens of ms). The laptop clock's synchronization was not
  logged, so latency is reported as estimated; its uncertainty is the unknown laptop clock error.
- *Horizontal discrepancy:* distance between the received position and the matched onboard estimate. The onboard
  estimate is logged at about 5 Hz, so the matched sample can be up to about 100 ms from the send time and the
  discrepancy includes vehicle motion over that interval; it is agreement between the onboard estimate and the
  received data, not absolute GPS accuracy.

## D. Supporting operational measurements (paired flights only)

These measurements aid interpretation of latency, update frequency and continuity. They are not additional
performance metrics, and no RF propagation, range, antenna or link-budget analysis is made.

**RSSI: source, units, direction.** Onboard PX4 topic `radio_status` in each ULog (logged at the receiver's report
rate), populated from MAVLink RADIO_STATUS generated by the UAV's ExpressLRS receiver in MAVLink mode. Field
mapping, following the ExpressLRS convention and consistent with the recorded ranges: `remote_rssi` = uplink RSSI
as a positive magnitude (48–85 in these logs), reported here as −value dBm; `rssi` = uplink link quality × 2.55
(147–254, i.e. 58–100 %); `remote_noise` is 0 throughout. This mapping was inferred from the value ranges and the
firmware convention, not verified against the source of the exact firmware build flown. **Direction: uplink**
(ground transmitter → UAV receiver), measured at the UAV. Position telemetry travels on the **downlink** (UAV →
ground); downlink RSSI was not logged (the ground tlogs contain no RADIO_STATUS), so the RSSI shown describes the
reverse direction of the same radio link.

**Distance.** The ground-station position was not logged. Distance is the **horizontal** distance between the
vehicle's onboard local position (`vehicle_local_position` x, y) and the PX4 home position in effect at the start of
the airborne window (the take-off point), used as a proxy for UAV-to-ground-station distance. The position of the
ground station relative to the take-off point was not recorded, so the true station distance may differ from this
proxy by up to that separation. The largest difference between 3-D and horizontal distance at a message is reported in
`supplemental/operational_coincidence.csv`.

**Timestamp alignment.** Each received message is matched to RSSI and position by its `time_boot_ms` (onboard boot
clock; nearest RSSI sample within 1 s, nearest position within 0.5 s). Estimated latency is as in Section C.
Inter-arrival intervals use ground (QGC) reception times only. For plotting, continuous onboard series (RSSI) are
placed on the ground timeline by adding the flight's median (arrival − send) time; this shifts them by at most the
latency spread (under 1 s).

**Coincidence analysis.** An interruption is an inter-arrival interval longer than two configured send periods.
Reported: Spearman rank correlation of estimated latency with uplink RSSI and with distance (rank-based, so no
linear relation is assumed); median RSSI and distance among the slowest 5 % of messages and during interruptions,
compared with the whole window. These describe co-occurrence only; signal strength and distance both vary with
flight phase, attitude and link traffic, so no causal conclusion is drawn.

**Reuse of earlier figures.** The per-flight figures in `report_v8` (`f3_latency`, `f6_radio_signal`,
`f7_latency_vs_distance`, `f9_update_intervals`) use the same latency calculation, but cover the whole armed period
rather than the airborne window, plot link quality and RSSI on one "raw units" axis, use a Pearson correlation, and
show intervals as histograms rather than over time. They are therefore not reused; `fig6_operational_<date>.png`
replaces them for this report. The earlier figures are unchanged.

## E. Limitations

- Bench latency is not directly measurable with the recorded clocks; only delivery, integrity, update frequency and
  continuity are clock-independent on the bench.
- Bench groups differ in more than the bridge implementation (Section B).
- The first two beacons of tests 4, 6 and 8 are missing from the UAV bridge log. They are assumed to have reached
  the bridge (log error) and counted at that stage only; if they were in fact never relayed (e.g. published before
  the bridge's ROS2 subscription was established), the bridge-stage rate is 99.3% (original) / 99.5% (updated) and
  the updated bridge lost no relayed beacons on the radio path.
- Test 11 contains an ~11 s ground-computer pause (no router data, then a burst holding the full 11 s of telemetry;
  the WSL decoder clock lagged the Windows router clock by ~1.3 s before, ~11.3 s for `tracking_id` 81–84 and ~2.5 s
  after). The latency samples of `tracking_id` 81–84, and the inter-arrival intervals that start or end at them,
  are excluded. With them, test 11's longest gap is 12.6 s on the decoder clock (between 84 and 85), ~13.7 s on
  the router clock (between 80 and 81).
- Flight telemetry is standard MAVLink telemetry, not the custom beacon messages; its performance does not show that
  beacons would perform the same in flight. End-to-end UAV-to-USV beacon communication was not tested and remains
  future work.
- Only two flights have onboard logs, so delivery, latency and integrity in flight rest on two flights.
- The competition flights include the flight that ended in the UAV damage; its gaps are kept because they occurred
  inside its airborne window.
