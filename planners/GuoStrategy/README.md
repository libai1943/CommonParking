# GuoStrategy

The planner tests direct entry, adjustment, repeated reversals and detours in order.

Fix the target bay and evaluate static maneuvers within the first feasible strategy. Moving-obstacle prediction and waiting fall outside these tasks. The internal clearance margin is 0.077 m beyond the planning envelope.

The search uses 19 maneuver templates across the four strategy levels and cuts off paths longer than 42 m. Within the first feasible level it ranks candidates by length plus 1.5 times the reversal count and 0.08 times the segment count. These weights and the cutoff are benchmark settings.

[Source study](https://doi.org/10.1016/j.robot.2026.105520) · [Paper and code index](../../protocol/literature_map.csv) · [Results and evaluation](../../README.md#results-by-case)

[guostrategy_mex.cpp](../../planners/GuoStrategy/guostrategy_mex.cpp)

After [setup](../../SETUP.md), run this example from the repository root in MATLAB. Choose a task number from 1 to 12. Use trial 1.

~~~matlab
SetupCommonParking();
[result, record] = RunRawPlanner('GuoStrategy',1,1,tempname);
~~~
