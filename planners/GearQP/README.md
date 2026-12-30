# GearQP

We adapt the mining-truck formulation to the benchmark car. Given a fresh path, MATLAB `quadprog` solves a spatial quadratic program for the initial squared speeds along each forward or reverse run. The resulting times set the gear boundaries on a grid of 399 equal intervals. The main CasADi problem varies total duration but keeps the interval count of each run fixed.

The minimum run length is 0.01 m. The reverse-distance penalty uses 4 m as its reference. On task 11, an initial reverse segment of just 0.221 mm received 81 intervals. Its optimized length was approximately 0.019 m.

[Source study](https://doi.org/10.1109/TVT.2025.3604481) · [Paper and code index](../../protocol/literature_map.csv) · [Results and evaluation](../../README.md#results-by-case)

[model_eliminated_nlp.py](../../planners/GearQP/model_eliminated_nlp.py) · [Plan_GearQP.m](../../planners/GearQP/Plan_GearQP.m)

After [setup](../../SETUP.md), run this example from the repository root in MATLAB. Choose a task number from 1 to 12. Use trial 1.

~~~matlab
SetupCommonParking();
[result, record] = RunRawPlanner('GearQP',1,1,tempname);
~~~
