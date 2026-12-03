# phase4b_flight_usv_team_ocs: charts by metric


## Data accuracy (`1_data_accuracy/`)

- `f4_position_difference.png`: 11/11: received position vs onboard estimate
- `onboard_vs_ground_log_152_2026-11-11-09-51-15.png`: 11/11: onboard log vs ground tlog
- **Not measured:** Only the 11/11 flight has an onboard log; the 11/13 flights can't be checked.

## Message delivery rate (`2_delivery_rate/`)

- `p4b_comp_1_messages_per_s.png`: Messages received (flights and ground)
- `p4b_comp_2_corrupted_frames.png`: Corrupted frames per 100 good
- `p4b_comp_3_message_loss.png`: Message loss (sequence gaps)
- `p4b_flights_1_messages_per_s.png`: Messages received per flight (tlog)
- `p4b_flights_2_seabird_loss.png`: Seabird status messages lost per flight
- `f5_link_rate.png`: 11/11: link message rate over the flight
- `f8_corruption_vs_distance.png`: 11/11: corruption vs distance

## End-to-end latency (`3_latency/`)

- `f3_latency.png`: 11/11: position message latency
- `f7_latency_vs_distance.png`: 11/11: latency vs distance
- `p4b_comp_6_command_latency.png`: Command latency (RunStart, run_start forwarding)

## Update frequency (`4_update_frequency/`)

- `p4b_flights_7_position_update_rate.png`: Position updates received per flight
- `f9_update_intervals.png`: 11/11: intervals between position updates
- `update_intervals.png`: Competition runs: update intervals
- `p4b_comp_5_ocs_heartbeats.png`: Team OCS heartbeat rate to RoboCommand

## System stability (`5_stability/`)

- `p4b_comp_4_worst_outage.png`: Longest UAV heartbeat gap in flight
- `p4b_flights_3_worst_outage.png`: Longest UAV heartbeat gap per flight (tlog)
- `p4b_flights_4_ocs_gap_in_flight.png`: Longest team OCS heartbeat gap in flight
- `f6_radio_signal.png`: 11/11: radio signal over the flight
- `f10_ocs_heartbeats.png`: 11/11: OCS heartbeats over the flight

## Context (not a metric) (`context/`)

- `competition_overview.png`: Competition runs, all panels
- `competition_timeline.png`: Timeline of the competition runs
- `phase4b_flights_overview.png`: Phase 4b flights, all panels
- `f1_flight_profile.png`: 11/11: altitude and flight modes
- `f2_ground_track.png`: 11/11: ground track coloured by latency
