# HuaTunnel

We substitute a fresh hybrid A* search for the paper’s graph search. The resulting route initializes the circular tunnels. At each node the planner probes eight rays for each of the eight covering discs. A blocked disc receives zero tunnel radius. The sampled radii constrain the optimization but cannot certify clearance between nodes.

The penalty loop allows up to three solves. Each retry starts from the preceding iterate of the same call. The planner checks the resulting vehicle footprint separately.

[Source study](https://doi.org/10.1109/TITS.2024.3358380) · [Paper and code index](../../protocol/literature_map.csv) · [Results and evaluation](../../README.md#results-by-case)

[HuaSolve.m](../../planners/HuaTunnel/HuaSolve.m) · [HuaTunnel_nlp.py](../../planners/HuaTunnel/HuaTunnel_nlp.py) · [Plan_HuaTunnel.m](../../planners/HuaTunnel/Plan_HuaTunnel.m)

After [setup](../../SETUP.md), run this example from the repository root in MATLAB. Choose a task number from 1 to 12. Use trial 1.

~~~matlab
SetupCommonParking();
[result, record] = RunRawPlanner('HuaTunnel',1,1,tempname);
~~~
