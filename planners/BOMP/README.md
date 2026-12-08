# BOMP

Bilevel J2 separation, MAKKT relaxation continuation and Legendre-Lobatto pseudospectral optimal control.

[Official publication](https://doi.org/10.1007/s41315-019-00109-z). Archive identity: A0263.

The common driver applies a 5000 ms online planning budget. Configurable hard distance margins use 0.01 m; native geometric abstractions are preserved. Algorithm parameters are explicit in the source configuration. All methods use the frozen common vehicle and cases.

Per-case outcomes and repeated-trial results are in [the current results](../../docs/case_outcomes.csv). Quality statistics include joint terminal/collision passes; every prescribed call remains in the success denominator.

From this planner directory, `Run_BOMP(1)` runs case 1. The shared `RunPlanner` entry accepts this module name and any case from 1 to 12.
