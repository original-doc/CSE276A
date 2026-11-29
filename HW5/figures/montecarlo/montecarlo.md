# HW5 Monte Carlo

| quantity | value |
|---|---|
| seeds | 30 (0 halted) |
| true coverage: mean [min, max] | 96.6 % [95.8, 97.2] |
| runs with true coverage >= 95 % | 30 / 30 |
| estimate - truth: mean [max] | 1.6 [2.3] points |
| true coverage before patching: mean [min] | 84.7 % [82.1] |
| time: mean [max] | 709 s [821] (sim: 1 s per look) |
| true center ever outside the arena | 0 runs |
| steps with the true center outside the fence | 32 in all runs |
| min body distance to the tag line | 4.3 cm |
| localization error delta: p95 [max] | 4.5 [14.8] cm |
| theorem 1 bound 0.052 - delta_max holds | 30 / 30 |
| lateral e, +x lanes: mean, sd | +4.8, 4.2 cm |
| lateral e, -x lanes: mean, sd | -3.6, 4.7 cm |
| lateral |e| max | 17.1 cm |
| theorem 2 condition s <= w - 2 e_max | 0.1349 <= -0.1736: no |
| theorem 3 seam area (lane middles), predicted from pooled e | 1.765 m^2 |
| theorem 3 seam area, simulated true: mean [sd] | 1.340 [0.159] m^2 |
| theorem 4 sweep time without corrections (model) vs simulated: mean | 285 s vs 488 s (288 steps; model 154 steps) |

![mc_coverage](mc_coverage.png)
![mc_safety](mc_safety.png)
![mc_lateral](mc_lateral.png)
