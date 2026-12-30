# FanMSDF

Vertex-to-edge tests in both directions separate the vehicle and each polygon.

Use a freshly computed seed to choose a local projection frame for each vehicle–obstacle pair. Time replaces the road coordinate to accommodate reversals.

[Source study](https://doi.org/10.1109/TSMC.2024.3412172) · [Paper and code index](../../protocol/literature_map.csv) · [Results and evaluation](../../README.md#results-by-case)

[model_nlp.py](../../planners/FanMSDF/model_nlp.py) · [Gates.m](../../planners/FanMSDF/+fanms/Gates.m)

After [setup](../../SETUP.md), run this example from the repository root in MATLAB. Choose a task number from 1 to 12. Use trial 1.

~~~matlab
SetupCommonParking();
[result, record] = RunRawPlanner('FanMSDF',1,1,tempname);
~~~
