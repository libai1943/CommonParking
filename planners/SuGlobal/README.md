# SuGlobal

Path smoothing by direction precedes a global trajectory optimization with triangle-area constraints.

Evaluate the global planning layer with a freshly computed seed and the common tracker. The paper's separate dynamic risk-field tracker is outside this comparison. MATLAB quadprog prepares the starting point for the main nonlinear solve.

The global solve keeps the [area-test edges](../TriangleArea/+triangle/AttachAreaBranches.m) selected by the initial trajectory. This can exclude a maneuver that requires a different separating edge.

[Source study](https://doi.org/10.1016/j.conengprac.2025.106423) · [Paper and code index](../../protocol/literature_map.csv) · [Results and evaluation](../../README.md#results-by-case)

[Plan_SuGlobal.m](../../planners/SuGlobal/Plan_SuGlobal.m) · [SuGlobal_nlp.py](../../planners/SuGlobal/SuGlobal_nlp.py) · [SuSeed.m](../../planners/SuGlobal/SuSeed.m)

After [setup](../../SETUP.md), run this example from the repository root in MATLAB. Choose a task number from 1 to 12. Use trial 1.

~~~matlab
SetupCommonParking();
[result, record] = RunRawPlanner('SuGlobal',1,1,tempname);
~~~
