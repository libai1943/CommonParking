# TDR_OBCA

Temporal and dual initialization precede the reformulated collision-avoidance program. He et al., [TDR-OBCA](https://ieeexplore.ieee.org/document/9483020), ACC, 2021.

In these independent tasks, the nonlinear program fixes final position, heading and zero speed. The terminal penalty therefore vanishes at a feasible solution. The previous-cycle steering and acceleration default to zero, so their change penalties also penalize control magnitude.

The separation constraints apply at the optimization nodes. Linear interpolation of the recorded positions and headings reveals overlap with obstacle 5 between nodes 335 and 336 on task 8 and with obstacle 4 between nodes 43 and 44 on task 11. Indices start at one. Both tracked executions remain contact-free. The [evaluation protocol](../../scoring/README.md) distinguishes the submitted poses from the executed motion.

The [speed initializer](+tdr/Speed.m) uses MATLAB quadprog for a convex subproblem. The [main trajectory optimization](model_nlp.py) uses CasADi with IPOPT and MA57. Its time includes the initializer. Each call separately measures a fresh hybrid A* search.

In a [configured MATLAB session](../../SETUP.md#run-one-planner), run from the repository root.

~~~matlab
SetupCommonParking();
[result, record] = Run_TDR_OBCA(1, 1, tempname);
~~~

The arguments select the scene (1 through 12), trial and output directory. Use trial 1. Omit the directory to return the result in memory. The [shared runner](../../RunRawPlanner.m) applies the [method settings](../../protocol/selected_settings.json) and saves native status separately from subsequent scoring.
