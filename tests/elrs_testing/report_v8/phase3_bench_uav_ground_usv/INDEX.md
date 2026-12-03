# phase3_bench_uav_ground_usv: charts by metric


## Data accuracy (`1_data_accuracy/`)

- `p3_6_data_quality.png`: OCS heartbeats suppressed as stale / with NaN fields

## Message delivery rate (`2_delivery_rate/`)

- `p3_4_commands_acked.png`: Commands relayed vs acknowledged

## End-to-end latency (`3_latency/`)

- `p3_5_round_trips.png`: RunStart / Restart round-trip times

## Update frequency (`4_update_frequency/`)

- `p3_1_hb_rate.png`: OCS heartbeat rate vs 2 Hz target
- `p3_3_hb_intervals.png`: Distribution of heartbeat intervals

## System stability (`5_stability/`)

- `p3_2_hb_gaps.png`: Heartbeat gaps (p95 / max) per session

## Context (not a metric) (`context/`)

- `phase3_bench_overview.png`: All panels together
