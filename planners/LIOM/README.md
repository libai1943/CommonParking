# LIOM

Fixed full-body disc cover, corridor reconstruction and iterative lightweight constrained optimal control.

[Official publication](https://doi.org/10.1109/TITS.2021.3109011). Archive identity: A0173.

The common driver applies a 5000 ms online planning budget. Configurable hard distance margins use 0.01 m; native geometric abstractions are preserved. Algorithm parameters are explicit in the source configuration. All methods use the frozen common vehicle and cases.

The mesh uses fifty intervals. The geometric disc cover and corridor mechanism are retained; its conservatism is not replaced by a different collision model.

Per-case outcomes and repeated-trial results are in [the current results](../../docs/case_outcomes.csv). Quality statistics include joint terminal/collision passes; every prescribed call remains in the success denominator.

From this planner directory, `Run_LIOM(1)` runs case 1. The shared `RunPlanner` entry accepts this module name and any case from 1 to 12.
