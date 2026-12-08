# LatticeOCP

Full-model motion primitives, lattice search and fixed-mode optimal-control refinement with matched cost/dynamics.

[Official publication](https://doi.org/10.1109/TIV.2020.2991951). Archive identity: A0012.

The common driver applies a 5000 ms online planning budget. Configurable hard distance margins use 0.01 m; native geometric abstractions are preserved. Algorithm parameters are explicit in the source configuration. All methods use the frozen common vehicle and cases.

Primitive and heuristic signatures must match the common vehicle. Its defining lattice initializer is retained instead of a generic warm start.

Per-case outcomes and repeated-trial results are in [the current results](../../docs/case_outcomes.csv). Quality statistics include joint terminal/collision passes; every prescribed call remains in the success denominator.

From this planner directory, `Run_LatticeOCP(1)` runs case 1. The shared `RunPlanner` entry accepts this module name and any case from 1 to 12.
