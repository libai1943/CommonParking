# PrAC

A motion-primitive lattice supports bidirectional search and graph smoothing.

Use the Section V lattice in SE(2) with forward and reverse Reeds–Shepp transitions. The reusable lattice contains no task data. The higher-order example in the paper uses a different state space.

The offline library stores relative motion primitives on a 0.4 m grid with 16 headings. At each expansion, the timed search tries a direct Reeds–Shepp connection between selected frontier states. The first feasible connection ends the search. A separate graph step then shortens the route. These steps do not guarantee global optimality.

[Source study](https://doi.org/10.1109/TITS.2023.3297068) · [Paper and code index](../../protocol/literature_map.csv) · [Results and evaluation](../../README.md#results-by-case)

[Plan_PrAC.m](../../planners/PrAC/Plan_PrAC.m)

After [setup](../../SETUP.md), run this example from the repository root in MATLAB. Choose a task number from 1 to 12. Use trial 1.

~~~matlab
SetupCommonParking();
[result, record] = RunRawPlanner('PrAC',1,1,tempname);
~~~
