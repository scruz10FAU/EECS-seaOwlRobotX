# phase2_flight_uav_ground: charts by metric


## Data accuracy (`1_data_accuracy/`)

- `f4_position_difference_2026-10-28.png`: 10-28 flight: received position vs onboard estimate (median 3.3 cm)
- `onboard_vs_ground_log_115_2026-10-28-15-02-30.png`: 10-28 flight: onboard log vs ground tlog, 4 panels
- Only the 10-28 flight has an onboard log; the other phase 2 flights can't be checked.

## Message delivery rate (`2_delivery_rate/`)

- `p2_flights_1_messages_per_s.png`: Messages received from the UAV per flight
- `p2_flights_2_seabird_loss.png`: Seabird status messages lost (radio loss)

## End-to-end latency (`3_latency/`)

- `f3_latency_2026-10-28.png`: 10-28 flight: position message latency, drone -> ground (median 0.16 s)
- `f7_latency_vs_distance_2026-10-28.png`: 10-28 flight: latency vs distance from take-off
- Only the 10-28 flight has an onboard log; latency can't be measured for the other phase 2 flights.

## Update frequency (`4_update_frequency/`)

- `p2_flights_7_position_update_rate.png`: Position updates received per second
- `f9_update_intervals_2026-10-28.png`: 10-28 flight: time between position updates, sent vs received

## System stability (`5_stability/`)

- `p2_flights_3_worst_outage.png`: Longest UAV heartbeat gap per flight
- `f6_radio_signal_2026-10-28.png`: 10-28 flight: radio signal reported onboard (RADIO_STATUS)

## Context (not a metric) (`context/`)

- `phase2_flights_overview.png`: All panels together
- `f1_flight_profile_2026-10-28.png`: 10-28 flight: altitude and flight mode
- `f2_ground_track_2026-10-28.png`: 10-28 flight: ground track coloured by latency

Full 10-28 flight chart set: `flight_2026-10-28/`. Link used on 10-28 was not logged at the ground.
