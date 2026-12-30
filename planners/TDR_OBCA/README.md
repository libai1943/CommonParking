# TDR_OBCA

Temporal and dual initialization precede the reformulated collision-avoidance program. He et al., [TDR-OBCA](https://ieeexplore.ieee.org/document/9483020), ACC, 2021.

The [speed initializer](+tdr/Speed.m) uses MATLAB quadprog for a convex subproblem. The [main trajectory optimization](model_nlp.py) uses CasADi with IPOPT and MA57. Its time includes the initializer. Each call separately measures a fresh hybrid A* search.

In a [configured MATLAB session](../../SETUP.md#run-one-planner), run from the repository root.

~~~matlab
SetupCommonParking();
[result, record] = Run_TDR_OBCA(1, 1, tempname);
~~~

The arguments select the scene (1 through 12), trial and output directory. Use trial 1. Omit the directory to return the result in memory. The [shared runner](../../RunRawPlanner.m) applies the [method settings](../../protocol/selected_settings.json) and saves native status separately from subsequent scoring.
