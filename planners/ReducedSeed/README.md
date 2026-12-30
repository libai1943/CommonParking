# ReducedSeed

A reduced initialization recovers the time step before the full trajectory solve.

We apply the reduced initialization and a triangle-area formulation to a single freshly searched route. The experiment excludes the separate enumeration of alternative homotopy classes.

In the full solve, the [area test](../TriangleArea/+triangle/AttachAreaBranches.m) keeps the contributing edges from the initialized geometry. This can restrict a move around a corner even when the path stays in the same route class.

[Source study](https://doi.org/10.1109/TIV.2022.3163335) · [Paper and code index](../../protocol/literature_map.csv) · [Results and evaluation](../../README.md#results-by-case)

[model_eliminated_nlp.py](../../planners/ReducedSeed/model_eliminated_nlp.py) · [Plan_ReducedSeed.m](../../planners/ReducedSeed/Plan_ReducedSeed.m)

After [setup](../../SETUP.md), run this example from the repository root in MATLAB. Choose a task number from 1 to 12. Use trial 1.

~~~matlab
SetupCommonParking();
[result, record] = RunRawPlanner('ReducedSeed',1,1,tempname);
~~~
