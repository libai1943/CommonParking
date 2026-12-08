# HJBA

Offline safe backward-reachable guidance, online connected-state sampling and parallel bidirectional heuristic branches.

[Official publication](https://doi.org/10.1109/TVT.2026.3677282). Archive identity: A0036.

The common driver applies a 5000 ms online planning budget. Configurable hard distance margins use 0.01 m; native geometric abstractions are preserved. Algorithm parameters are explicit in the source configuration. All methods use the frozen common vehicle and cases.

Reachability preparation is offline as in the paper. Connected states are sampled from the safe reachable set in the case frame.

Per-case outcomes and repeated-trial results are in [the current results](../../docs/case_outcomes.csv). Quality statistics include joint terminal/collision passes; every prescribed call remains in the success denominator.

From this planner directory, `Run_HJBA(1)` runs case 1. The shared `RunPlanner` entry accepts this module name and any case from 1 to 12.
