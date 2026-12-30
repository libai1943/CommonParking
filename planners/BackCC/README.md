# BackCC

Working backward from the goal, the planner fits continuous-curvature connections along a freshly searched path, following Sections IV-C and IV-D. For each connection, a local speed cap determines the curvature-rate bound. The planner exports geometry to the common timing procedure. The controller does not receive these local speed caps as additional constraints.

[Source study](https://doi.org/10.1109/TCST.2006.890289) · [Paper and code index](../../protocol/literature_map.csv) · [Results and evaluation](../../README.md#results-by-case)

[Plan_BackCC.m](../../planners/BackCC/Plan_BackCC.m)

After [setup](../../SETUP.md), run this example from the repository root in MATLAB. Choose a task number from 1 to 12. Use trial 1.

~~~matlab
SetupCommonParking();
[result, record] = RunRawPlanner('BackCC',1,1,tempname);
~~~
