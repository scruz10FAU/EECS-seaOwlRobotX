# phase2_flight_uav_ground: charts by metric


## Data accuracy (`1_data_accuracy/`)

- **Not measured:** No onboard logs for these flights, so received values can't be compared with what was sent.

## Message delivery rate (`2_delivery_rate/`)

- `p2_flights_1_messages_per_s.png`: Messages received from the UAV per flight
- `p2_flights_2_seabird_loss.png`: Seabird status messages lost (radio loss)

## End-to-end latency (`3_latency/`)

- **Not measured:** No onboard logs; the drone's boot clock can't be tied to arrival times, so one-way latency can't be measured.

## Update frequency (`4_update_frequency/`)

- `p2_flights_7_position_update_rate.png`: Position updates received per second

## System stability (`5_stability/`)

- `p2_flights_3_worst_outage.png`: Longest UAV heartbeat gap per flight

## Context (not a metric) (`context/`)

- `phase2_flights_overview.png`: All panels together
