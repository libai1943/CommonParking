# CaoNeighbor

The optimizer queries nearby obstacles and updates its collision constraints as the trajectory changes.

Use the Section V refinement stage with a fresh hybrid A* search and its speed profile in place of the paper's front end.

New vehicle–obstacle pairs start with zero dual multipliers. Recurring pairs retain their previous multipliers. Each outer iteration solves jointly for the states and multipliers, so the zero initial values do not certify separation. All twelve recorded tasks ended after the first iteration. The results therefore reveal little about the effect of later neighbor updates.

[Source study](https://doi.org/10.1109/TITS.2025.3605300) · [Paper and code index](../../protocol/literature_map.csv) · [Results and evaluation](../../README.md#results-by-case)

[CaoNeighbor_nlp.py](../../planners/CaoNeighbor/CaoNeighbor_nlp.py) · [Plan_CaoNeighbor.m](../../planners/CaoNeighbor/Plan_CaoNeighbor.m)

After [setup](../../SETUP.md), run this example from the repository root in MATLAB. Choose a task number from 1 to 12. Use trial 1.

~~~matlab
SetupCommonParking();
[result, record] = RunRawPlanner('CaoNeighbor',1,1,tempname);
~~~
