# SigPark

A chance constraint bounds acceleration under additive uncertainty during time optimization.

Use deterministic quadrature for the acceleration chance constraint. Check obstacle separation on the common fixed map and supply a fresh initial trajectory for each task. The area tolerance is 0.025 m².

[Source study](https://doi.org/10.1109/TVT.2023.3342421) · [Paper and code index](../../protocol/literature_map.csv) · [Results and evaluation](../../README.md#results-by-case)

[model_eliminated_nlp.py](../../planners/SigPark/model_eliminated_nlp.py) · [Plan_SigPark.m](../../planners/SigPark/Plan_SigPark.m) · [Solve.m](../../planners/SigPark/+sg19/Solve.m)

After [setup](../../SETUP.md), run this example from the repository root in MATLAB. Choose a task number from 1 to 12. Use trial 1.

~~~matlab
SetupCommonParking();
[result, record] = RunRawPlanner('SigPark',1,1,tempname);
~~~
