# phase4a_flight_local_ocs: charts by metric


## Data accuracy (`1_data_accuracy/`)

- **Not measured:** No onboard logs for these flights, so received values can't be compared with what was sent.

## Message delivery rate (`2_delivery_rate/`)

- `p4a_flights_1_messages_per_s.png`: Messages received from the UAV per flight
- `p4a_flights_2_seabird_loss.png`: Seabird status messages lost (radio loss)

## End-to-end latency (`3_latency/`)

- `p4a_flights_5_runstart_rtt.png`: RunStart: RoboCommand -> OCS -> UAV -> ACK
- `p4a_flights_6_restart_rtt.png`: Restart: ground -> UAV -> ACK

## Update frequency (`4_update_frequency/`)

- `p4a_flights_7_position_update_rate.png`: Position updates received per second

## System stability (`5_stability/`)

- `p4a_flights_3_worst_outage.png`: Longest UAV heartbeat gap per flight
- `p4a_flights_4_ocs_gap_in_flight.png`: Longest OCS -> RoboCommand heartbeat gap in flight

## Context (not a metric) (`context/`)

- `phase4a_flights_overview.png`: All panels together
