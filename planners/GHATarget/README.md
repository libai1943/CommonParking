# GHATarget

A search from the target provides candidate direction sequences for conditional trajectory optimization.

Apply the truck model to the benchmark passenger car. Evaluate up to 200 target candidates with distinct forward and reverse actions, then refine only the selected candidate on the common mesh. The search alone adds 0.096 m per side.

[Source study](https://doi.org/10.1109/TIV.2022.3214777) · [Paper and code index](../../protocol/literature_map.csv) · [Results and evaluation](../../README.md#results-by-case)

[model_nlp.py](../../planners/GHATarget/model_nlp.py) · [Plan_GHATarget.m](../../planners/GHATarget/Plan_GHATarget.m) · [SolveTarget.m](../../planners/GHATarget/SolveTarget.m)

After [setup](../../SETUP.md), run this example from the repository root in MATLAB. Choose a task number from 1 to 12. Use trial 1.

~~~matlab
SetupCommonParking();
[result, record] = RunRawPlanner('GHATarget',1,1,tempname);
~~~
