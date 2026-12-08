# GuidanceRules

Fixed reverse-turn/straight/turn guidance and analytic common-bicycle calibration; unsupported endpoint headings are not repaired by another planner.

[Official publication](https://doi.org/10.1109/JAS.2019.1911855). Archive identity: A0276.

The common driver applies a 5000 ms online planning budget. Configurable hard distance margins use 0.01 m; native geometric abstractions are preserved. Algorithm parameters are explicit in the source configuration. All methods use the frozen common vehicle and cases.

Original maneuver and geometry domains are retained; an unrelated planner is not substituted for unsupported inputs.

Per-case outcomes and repeated-trial results are in [the current results](../../docs/case_outcomes.csv). Quality statistics include joint terminal/collision passes; every prescribed call remains in the success denominator.

From this planner directory, `Run_GuidanceRules(1)` runs case 1. The shared `RunPlanner` entry accepts this module name and any case from 1 to 12.
