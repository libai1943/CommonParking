# HA_CG

Continuous-pose Hybrid A* with obstacle/nonholonomic heuristics, analytic RS links and handwritten conjugate-gradient smoothing.

[Official publication](https://doi.org/10.1177/0278364909359210). Archive identity: A0049.

The common driver applies a 5000 ms online planning budget. Configurable hard distance margins use 0.01 m; native geometric abstractions are preserved. Algorithm parameters are explicit in the source configuration. All methods use the frozen common vehicle and cases.

Per-case outcomes and repeated-trial results are in [the current results](../../docs/case_outcomes.csv). Quality statistics include joint terminal/collision passes; every prescribed call remains in the success denominator.

From this planner directory, `Run_HA_CG(1)` runs case 1. The shared `RunPlanner` entry accepts this module name and any case from 1 to 12.
