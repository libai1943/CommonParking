# IPDDP

The primal–dual interior-point differential dynamic programming solver accepts an infeasible starting trajectory. At each nonterminal node, a fresh initial path selects one separating half-space per obstacle. The recursion keeps those half-spaces fixed and adds 0.025 m of clearance. The horizon is 2.1 times the initial duration. The initialization thus restricts which side of an obstacle the vehicle can take and how long it has to complete the maneuver.

[Source study](https://doi.org/10.1109/TCST.2021.3049416) · [Paper and code index](../../protocol/literature_map.csv) · [Results and evaluation](../../README.md#results-by-case)

[Plan_IPDDP.m](../../planners/IPDDP/Plan_IPDDP.m)

After [setup](../../SETUP.md), run this example from the repository root in MATLAB. Choose a task number from 1 to 12. Use trial 1.

~~~matlab
SetupCommonParking();
[result, record] = RunRawPlanner('IPDDP',1,1,tempname);
~~~
