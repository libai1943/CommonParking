# PointGap

Two parallel planes bound a separating gap at each configuration.

Fit an independent plane direction and midpoint for each pose and obstacle. Check all vehicle corners and polygon vertices.

[Source study](https://doi.org/10.1109/TTE.2024.3480141) · [Paper and code index](../../protocol/literature_map.csv) · [Results and evaluation](../../README.md#results-by-case)

[model_nlp.py](../../planners/PointGap/model_nlp.py) · [Plan_PointGap.m](../../planners/PointGap/Plan_PointGap.m)

After [setup](../../SETUP.md), run this example from the repository root in MATLAB. Choose a task number from 1 to 12. Use trial 1.

~~~matlab
SetupCommonParking();
[result, record] = RunRawPlanner('PointGap',1,1,tempname);
~~~
