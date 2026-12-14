# Mission metrics

**Result: SUCCESS**. 324.3 s simulated, 1306.1 s real (RTF 0.248).

Errors and distances are from the simulator ground truth; "perceived" is what the robots measured themselves.

| Criterion | Value | Perceived | Limit | Result |
|---|---|---|---|---|
| Final state | DONE |  | DONE | pass |
| Slot error, tiago_1 | 1.43 cm / -0.43 deg | 0.59 cm / 0.57 deg | <= 3 cm / 3 deg | pass |
| Slot error, tiago_2 | 1.26 cm / 0.18 deg | 0.78 cm / -0.17 deg | <= 3 cm / 3 deg | pass |
| Panel placement error on stand B | 0.86 cm / -0.48 deg | 0.47 cm / -0.51 deg | <= 3 cm / 3 deg | pass |
| Peak internal force, \|F_int\| | 3.421 N |  | < 15 N | pass |
| Peak panel tilt | 0.109 deg |  | < 5 deg | pass |
| Minimum robot-robot distance (footprints) | 1.608 m |  | >= 0.6 m | pass |

| Mission state | Simulated time [s] |
|---|---|
| INIT | 15.1 |
| APPROACH | 72.0 |
| GRASP | 51.4 |
| TRANSPORT | 170.7 |
| PLACE | 30.1 |
