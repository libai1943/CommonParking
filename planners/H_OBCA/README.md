# H_OBCA

Convex-set distance duality, nonnegative separation certificates and a vehicle-constrained trajectory NLP.

[Official publication](https://doi.org/10.1109/TCST.2019.2949540). Archive identity: A0334;A0339.

The common driver applies a 5000 ms online planning budget. Configurable hard distance margins use 0.01 m; native geometric abstractions are preserved. Algorithm parameters are explicit in the source configuration. All methods use the frozen common vehicle and cases.

The benchmark uses the OBCA distance-duality mechanism from the journal work, with a common five-state vehicle and a Hybrid-A*-initialized parking realization.

Per-case outcomes and repeated-trial results are in [the current results](../../docs/case_outcomes.csv). Quality statistics include joint terminal/collision passes; every prescribed call remains in the success denominator.

From this planner directory, `Run_H_OBCA(1)` runs case 1. The shared `RunPlanner` entry accepts this module name and any case from 1 to 12.
