# HW5 Monte Carlo

| quantity | value |
|---|---|
| seeds | 30 (0 halted) |
| true coverage: mean [min, max] | 96.6 % [95.5, 97.5] |
| runs with true coverage >= 95 % | 30 / 30 |
| estimate - truth: mean [max] | 1.6 [2.5] points |
| true coverage before patching: mean [min] | 84.9 % [81.7] |
| time: mean [max] | 732 s [842] (sim: 1 s per look) |
| true center ever outside the arena | 0 runs |
| steps with the true center outside the fence | 26 in all runs |
| min body distance to the tag line | 3.2 cm |
| localization error delta: p95 [max] | 4.5 [16.0] cm |
| theorem 1 bound 0.052 - delta_max holds | 30 / 30 |
| lateral e, +x lanes: mean, sd | +4.6, 4.3 cm |
| lateral e, -x lanes: mean, sd | -3.7, 4.7 cm |
| lateral |e| max | 19.2 cm |
| theorem 2 condition s <= w - 2 e_max | 0.1349 <= -0.2158: no |
| theorem 3 seam area (lane middles), predicted from pooled e | 1.753 m^2 |
| theorem 3 seam area, simulated true: mean [sd] | 1.328 [0.159] m^2 |
| theorem 4 sweep time without corrections (model) vs simulated: mean | 296 s vs 504 s (289 steps; model 154 steps) |

![mc_coverage](mc_coverage.png)
![mc_safety](mc_safety.png)
![mc_lateral](mc_lateral.png)
