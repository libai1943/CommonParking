# CubicSDO

Direct collocation optimizes the maneuver and its duration using cubic polynomials.

Use 133 elements with three intervals per element and shared endpoints, giving 400 uniformly timed configurations. The area tolerance is 0.028 m².

[Source study](https://doi.org/10.1109/TITS.2016.2546386) · [Paper and code index](../../protocol/literature_map.csv) · [Results and evaluation](../../README.md#results-by-case)

[model_eliminated_nlp.py](../../planners/CubicSDO/model_eliminated_nlp.py) · [Plan_CubicSDO.m](../../planners/CubicSDO/Plan_CubicSDO.m)

After [setup](../../SETUP.md), run this example from the repository root in MATLAB. Choose a task number from 1 to 12. Use trial 1.

~~~matlab
SetupCommonParking();
[result, record] = RunRawPlanner('CubicSDO',1,1,tempname);
~~~
