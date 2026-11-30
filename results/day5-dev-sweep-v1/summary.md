# Sweep summary

Lua controller (a supplied script took control in every run). Suite dev-sweep v1, 100 runs.

Evidence: equipment-check. Fault columns: fault confirmed injected.

| Measure | Value |
|---|---|
| Runs planned by the sweep | 100 |
| Runs in the folder | 100 |
| Runs flown (infrastructure failures left out) | 100 |
| Runs with a touchdown | 100 |
| Landed on the pad (within 0.25 m) | 85 |
| On-pad rate of the flown runs | 0.850 |
| 95 % Wilson interval of that rate | 0.767 to 0.907 |
| CEP50 (m) | 0.033 |
| CEP95 (m) | 5.092 |
| Largest touchdown error (m) | 22.549 |
| Mean touchdown point, east / north of the pad centre (m) | -0.254 / -0.528 |

## Outcome classes

| Class | Runs | no fault | stale altitude | GPS glitch | GPS loss | assigned, not confirmed injected |
|---|---|---|---|---|---|---|
| landed on pad | 85 | 32 | 24 | 15 | 14 | 0 |
| landed off pad | 2 | 0 | 0 | 2 | 0 | 0 |
| failsafe | 0 | 0 | 0 | 0 | 0 | 0 |
| abort | 13 | 1 | 0 | 4 | 8 | 0 |
| crash | 0 | 0 | 0 | 0 | 0 | 0 |
| timeout | 0 | 0 | 0 | 0 | 0 | 0 |
| not armed | 0 | 0 | 0 | 0 | 0 | 0 |
| no touchdown seen | 0 | 0 | 0 | 0 | 0 | 0 |
| infrastructure | 0 | 0 | 0 | 0 | 0 | 0 |

A run is in a fault column only when its record proves that the fault was switched on: every switch-on request got its own reply. Other runs with an assigned fault are in the last column.

## Fault exposure

| Fault | Runs assigned | Confirmed injected | Whole duration confirmed (on and off) |
|---|---|---|---|
| stale altitude | 24 | 24 | 11 |
| GPS glitch | 21 | 21 | 18 |
| GPS loss | 22 | 22 | 21 |

Compare faults only over runs with a confirmed injection. A run whose whole duration is not confirmed met a shorter fault, for example because it landed first.

Every run is in `runs.csv`. Definitions: `docs/sweep.md`.
