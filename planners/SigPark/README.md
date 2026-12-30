# SigPark

We interpret 0.03 as the scale of the exponential disturbance in the acceleration constraint. With the rate of 0.03 printed alongside Eq. (33), an interval of width 1.5 could contain at most 4.4% of the probability mass, below the required 90%. The deterministic quadrature uses 200,000 equal-probability points and k = 1,500.

A fresh initial trajectory determines the [edges used in the area tests](../TriangleArea/+triangle/AttachAreaBranches.m). The optimizer keeps them fixed, which can restrict movement around corners. The area tolerance is 0.025 m².

[Source study](https://doi.org/10.1109/TVT.2023.3342421) · [Paper and code index](../../protocol/literature_map.csv) · [Results and evaluation](../../README.md#results-by-case)

[model_eliminated_nlp.py](../../planners/SigPark/model_eliminated_nlp.py) · [Plan_SigPark.m](../../planners/SigPark/Plan_SigPark.m) · [Solve.m](../../planners/SigPark/+sg19/Solve.m)

After [setup](../../SETUP.md), run this example from the repository root in MATLAB. Choose a task number from 1 to 12. Use trial 1.

~~~matlab
SetupCommonParking();
[result, record] = RunRawPlanner('SigPark',1,1,tempname);
~~~
