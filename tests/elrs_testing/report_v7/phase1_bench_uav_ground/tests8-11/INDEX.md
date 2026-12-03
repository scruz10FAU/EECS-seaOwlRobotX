# phase1_bench_uav_ground/tests8-11: charts by metric


## Data accuracy (`1_data_accuracy/`)

- `5_data_accuracy.png`: Detections received with all fields correct (%), max position error

## Message delivery rate (`2_delivery_rate/`)

- `1_delivery_rate.png`: Detections delivered end-to-end and radio frames received (%)
- `delivery_timeline.png`: Which detections arrived, over time

## End-to-end latency (`3_latency/`)

- `2_latency.png`: End-to-end latency, publish to ground output
- `latency_by_hop.png`: Latency split by hop
- `latency_over_time.png`: Latency over each test

## Update frequency (`4_update_frequency/`)

- `3_update_frequency.png`: Update rate achieved at ground vs published rate
- `update_intervals.png`: Distribution of intervals between updates

## System stability (`5_stability/`)

- `4_worst_outage.png`: Longest gap between updates vs publish period
- `6_link_health.png`: Corrupt frames and autopilot telemetry lost (% of frames)
- `link_load.png`: Link load over each test

## Context (not a metric) (`context/`)

- `overview.png`: All six panels together
