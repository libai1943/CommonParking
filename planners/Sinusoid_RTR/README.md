# Sinusoid_RTR

Nonlinear sinusoidal local steering in a separate obstacle-routing/subdivision adapter.

[Official publication](https://www.scopus.com/pages/publications/0025557975?origin=resultslist). Archive identity: A0222.

The common driver applies a 5000 ms online planning budget. Configurable hard distance margins use 0.01 m; native geometric abstractions are preserved. Algorithm parameters are explicit in the source configuration. All methods use the frozen common vehicle and cases.

Per-case outcomes and repeated-trial results are in [the current results](../../docs/case_outcomes.csv). Quality statistics include joint terminal/collision passes; every prescribed call remains in the success denominator.

An RTR frontend constructs the obstacle route. Every accepted local connection uses the nonlinear sinusoidal steering equations; the original local steering construction is distinguished from the routing frontend.

From this planner directory, `Run_Sinusoid_RTR(1)` runs case 1. The shared `RunPlanner` entry accepts this module name and any case from 1 to 12.
