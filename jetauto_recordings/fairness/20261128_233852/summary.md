# Who enters the box first (car 0 = the real robot)

40 runs per line; robot model: dead time 0.16 s, accel 1.2 m/s^2, placement sigma 0.02 m / 2.0 deg, pose noise 0.005 m.

| scenario | setting | cars | first into the box: share (95% CI) | robot first | chi-square p (fair if > 0.05) |
|---|---|---|---|---|---|
| floor_intersection_4 | old (seed 0, lockstep) | 4 | car 0: 60% (45%-74%) / car 1: 40% (26%-55%) / car 2: 0% (0%-9%) / car 3: 0% (0%-9%) | 24/40 | 2.23e-09 |
| floor_intersection_4 | new (random seed, async) | 4 | car 0: 18% (9%-32%) / car 1: 35% (22%-50%) / car 2: 15% (7%-29%) / car 3: 32% (20%-48%) | 7/40 | 0.172 |
