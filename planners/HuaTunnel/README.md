# HuaTunnel

Circular tunnels bound the trajectory during exterior-penalty optimization.

Substitute a freshly searched route for the paper's graph search. Accumulate the tunnel residuals of the eight covering discs.

[Source study](https://doi.org/10.1109/TITS.2024.3358380) · [Paper and code index](../../protocol/literature_map.csv) · [Results and evaluation](../../README.md#results-by-case)

[HuaSolve.m](../../planners/HuaTunnel/HuaSolve.m) · [HuaTunnel_nlp.py](../../planners/HuaTunnel/HuaTunnel_nlp.py) · [Plan_HuaTunnel.m](../../planners/HuaTunnel/Plan_HuaTunnel.m)

After [setup](../../SETUP.md), run this example from the repository root in MATLAB. Choose a task number from 1 to 12. Use trial 1.

~~~matlab
SetupCommonParking();
[result, record] = RunRawPlanner('HuaTunnel',1,1,tempname);
~~~
