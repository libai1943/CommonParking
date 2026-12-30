# IPDDP

Primal–dual interior-point differential dynamic programming updates an initially infeasible trajectory.

Apply the infeasible-start formulation to a freshly computed seed, benchmark car and static polygons. Only a successful solver return qualifies.

[Source study](https://doi.org/10.1109/TCST.2021.3049416) · [Paper and code index](../../protocol/literature_map.csv) · [Results and evaluation](../../README.md#results-by-case)

[Plan_IPDDP.m](../../planners/IPDDP/Plan_IPDDP.m)

After [setup](../../SETUP.md), run this example from the repository root in MATLAB. Choose a task number from 1 to 12. Use trial 1.

~~~matlab
SetupCommonParking();
[result, record] = RunRawPlanner('IPDDP',1,1,tempname);
~~~
