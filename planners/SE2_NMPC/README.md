# SE2_NMPC

Wrapped-angle difference/increment operators and constrained nonlinear motion planning on SE(2).

[Official publication](https://doi.org/10.23919/ECC54610.2021.9654872). Archive identity: A0255.

The common driver applies a 5000 ms online planning budget. Configurable hard distance margins use 0.01 m; native geometric abstractions are preserved. Algorithm parameters are explicit in the source configuration. All methods use the frozen common vehicle and cases.

Per-case outcomes and repeated-trial results are in [the current results](../../docs/case_outcomes.csv). Quality statistics include joint terminal/collision passes; every prescribed call remains in the success denominator.

From this planner directory, `Run_SE2_NMPC(1)` runs case 1. The shared `RunPlanner` entry accepts this module name and any case from 1 to 12.
