# CPRM

Holonomic control roadmap, configuration/arc customization, route query and cubic B-spline smoothing.

[Official publication](https://www.scopus.com/pages/publications/0035560057?origin=resultslist). Archive identity: A0267.

The common driver applies a 5000 ms online planning budget. Configurable hard distance margins use 0.01 m; native geometric abstractions are preserved. Algorithm parameters are explicit in the source configuration. All methods use the frozen common vehicle and cases.

Per-case outcomes and repeated-trial results are in [the current results](../../docs/case_outcomes.csv). Quality statistics include joint terminal/collision passes; every prescribed call remains in the success denominator.

From this planner directory, `Run_CPRM(1)` runs case 1. The shared `RunPlanner` entry accepts this module name and any case from 1 to 12.
