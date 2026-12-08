# ReedsSheppBaseline

Shortest analytic signed line/circle connection, independently rejected when it intersects obstacles.

[Official publication](https://doi.org/10.2140/pjm.1990.145.367). Archive identity: A0250.

The common driver applies a 5000 ms online planning budget. Configurable hard distance margins use 0.01 m; native geometric abstractions are preserved. Algorithm parameters are explicit in the source configuration. All methods use the frozen common vehicle and cases.

This local connector is obstacle-free by construction; obstacle rejection is not a global obstacle-avoidance planning stage.

Per-case outcomes and repeated-trial results are in [the current results](../../docs/case_outcomes.csv). Quality statistics include joint terminal/collision passes; every prescribed call remains in the success denominator.

From this planner directory, `Run_ReedsSheppBaseline(1)` runs case 1. The shared `RunPlanner` entry accepts this module name and any case from 1 to 12.
