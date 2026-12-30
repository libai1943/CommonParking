# GHATarget

We adapt the mining-truck planner to the benchmark passenger car. The backward search targets 200 candidates, tightens the steering limit in reverse and adds a 0.096 m margin per side during search. The optimizer refines the selected candidate on the common mesh. It constrains speed signs according to the selected directions and leaves final steering free.

The search penalizes runs shorter than 0.6 m between reversals. The optimizer imposes no minimum distance between them. On task 2, two runs measure approximately 0.425 m and 0.507 m by Eq. (5). To reproduce those distances, sum `abs(v) * Δt` between successive sign changes, counting the first sample of each new sign as its index and including both endpoint indices. See [the calculation](../../tests/check_stage_evidence.py).

[Source study](https://doi.org/10.1109/TIV.2022.3214777) · [Paper and code index](../../protocol/literature_map.csv) · [Results and evaluation](../../README.md#results-by-case)

[model_nlp.py](../../planners/GHATarget/model_nlp.py) · [Plan_GHATarget.m](../../planners/GHATarget/Plan_GHATarget.m) · [SolveTarget.m](../../planners/GHATarget/SolveTarget.m)

After [setup](../../SETUP.md), run this example from the repository root in MATLAB. Choose a task number from 1 to 12. Use trial 1.

~~~matlab
SetupCommonParking();
[result, record] = RunRawPlanner('GHATarget',1,1,tempname);
~~~
