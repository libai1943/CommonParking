# GearQP

A spatial quadratic program assigns squared speeds before gear-constrained trajectory optimization.

Replace the mining truck with the benchmark car and supply a freshly searched route to the speed and gear stages. MATLAB quadprog supplies the initial squared-speed profile for the main CasADi trajectory optimization.

[Source study](https://doi.org/10.1109/TVT.2025.3604481) · [Paper and code index](../../protocol/literature_map.csv) · [Results and evaluation](../../README.md#results-by-case)

[model_eliminated_nlp.py](../../planners/GearQP/model_eliminated_nlp.py) · [Plan_GearQP.m](../../planners/GearQP/Plan_GearQP.m)

After [setup](../../SETUP.md), run this example from the repository root in MATLAB. Choose a task number from 1 to 12. Use trial 1.

~~~matlab
SetupCommonParking();
[result, record] = RunRawPlanner('GearQP',1,1,tempname);
~~~
