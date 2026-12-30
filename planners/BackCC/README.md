# BackCC

A backward matching procedure constructs continuous-curvature connections along a discrete route.

Use a freshly computed path as the input to the continuous-curvature construction in Sections IV-C and IV-D. The common controller executes the result.

[Source study](https://doi.org/10.1109/TCST.2006.890289) · [Paper and code index](../../protocol/literature_map.csv) · [Results and evaluation](../../README.md#results-by-case)

[Plan_BackCC.m](../../planners/BackCC/Plan_BackCC.m)

After [setup](../../SETUP.md), run this example from the repository root in MATLAB. Choose a task number from 1 to 12. Use trial 1.

~~~matlab
SetupCommonParking();
[result, record] = RunRawPlanner('BackCC',1,1,tempname);
~~~
