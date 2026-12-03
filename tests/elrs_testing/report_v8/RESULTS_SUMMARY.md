# Results summary

| Phase | Accuracy | Delivery | Latency (median) | Update rate (% of target) | Longest gap |
|---|---|---|---|---|---|
| 1 Bench UAV→ground (old bridge) | 100% | 75% | 1.69 s | 76% | 20.9 s |
| 1 Bench UAV→ground (new bridge) | 100% | 99.5% | 0.73 s | 99% | 12.6 s |
| 2 Flight UAV→ground | 3.3 cm | 100% | 0.16 s | 99% | 2.0 s |
| 3 Bench UAV→ground→OCS | 97.4% | 87% | 0.31 s | 90% | 16.2 s ¹ |
| 4a Flight, local OCS | 99.5% | 100% | 0.92 s | 92% / 92% ² | 8.6 s |
| 4b Competition, USV team OCS | 3.5 cm | 98% | 0.48 s | 71% | 21.0 s |

- **Accuracy:** phase 1 is beacon fields received correctly. Phases 2 and 4b are position error against the onboard log. Phases 3 and 4a are the share of OCS heartbeats that were valid (not stale, no NaN fields).
- **Delivery and latency:** phase 1 counts beacons. Phases 2 and 4b count positions, taken from the one flight in each phase that has an onboard log. Phases 3 and 4a count commands acknowledged, with latency as the command round-trip time.
- **Longest gap:** phases 1, 2, 4a and 4b use the longest gap between position or beacon updates while flying. Phase 3 uses the OCS heartbeat gap.
- **¹** Excludes periods when the OCS had no UAV data to report (stale-suppressed or no UAV input) and OCS restarts. 95% of gaps were under 1.6 s. During some UAV outages the OCS went silent instead of logging stale data.
- **²** Position updates / OCS heartbeats.
- **Flights only:** phases 2 and 4a count only airborne segments, meaning hover throttle (median of at least 20%) while altitude reads at least 1 m. The 18 armed ground tests are listed in `ground_tests_armed_not_flown/`.

All other numbers combine every test or flight in the phase. Details are in the per-phase folders.
