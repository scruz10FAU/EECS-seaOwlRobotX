# Results summary

| Phase | Accuracy | Delivery | Latency (median) | Update rate (% of target) | Longest gap |
|---|---|---|---|---|---|
| 1 Bench UAV→ground (old bridge) | 100% | 75% | 1.69 s | 76% | 20.9 s |
| 1 Bench UAV→ground (new bridge) | 100% | 99.5% | 0.73 s | 99% | 12.6 s |
| 2 Flight UAV→ground | 3.3 cm | 100% | 0.16 s | 99% | 2.2 s |
| 3 Bench UAV→ground→OCS | 96.6% | 74% | 0.34 s | 90% | 38.4 s ¹ |
| 4a Flight, local OCS | 98.4% | 96% | 0.31 s | 100% / 92% ² | 8.6 s |
| 4b Competition, USV team OCS | 3.5 cm | 98% | 0.48 s | 71% | 21.0 s |

- **Accuracy:** phase 1 is beacon fields received correctly. Phases 2 and 4b are position error against the onboard log. Phases 3 and 4a are the share of OCS heartbeats that were valid (not stale, no NaN fields).
- **Delivery and latency:** phase 1 counts beacons. Phases 2 and 4b count positions, taken from the one flight in each phase that has an onboard log. Phases 3 and 4a count commands acknowledged, with latency as the command round-trip time.
- **¹** Excludes periods when the OCS had no UAV data to report (heartbeat suppressed as stale) and OCS restarts. 95% of gaps were under 1.6 s.
- **²** Position updates / OCS heartbeats.

All other numbers combine every test or flight in the phase. Details are in the per-phase folders.
