# DFTPAV_Path

Differential-flatness MINCO polynomial coefficients, movable gear-shift points and joint spatial-temporal optimization; optimized geometry is submitted.

[Official publication](https://doi.org/10.1109/TITS.2023.3315320). Archive identity: A0084.

The common driver applies a 5000 ms online planning budget. Configurable hard distance margins use 0.01 m; native geometric abstractions are preserved. Algorithm parameters are explicit in the source configuration. All methods use the frozen common vehicle and cases.

Two-second initial polynomial pieces and a reserved export interval fit the fixed budget. A nonconverged incumbent is accepted only after native sampled constraints pass, and is labeled separately.

Per-case outcomes and repeated-trial results are in [the current results](../../docs/case_outcomes.csv). Quality statistics include joint terminal/collision passes; every prescribed call remains in the success denominator.

From this planner directory, `Run_DFTPAV_Path(1)` runs case 1. The shared `RunPlanner` entry accepts this module name and any case from 1 to 12.
