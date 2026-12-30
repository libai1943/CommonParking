# IndirectOCP

An indirect optimal control formulation constructs a parking trajectory. [Method reference](https://doi.org/10.1109/ACCESS.2023.3330431).

In a [configured MATLAB session](../../SETUP.md#run-one-planner), run from the repository root.

~~~matlab
SetupCommonParking();
[result, record] = Run_IndirectOCP(1, 1, tempname);
~~~

The arguments select the scene (1 through 12), trial and output directory. Use trial 1. Omit the directory to return the result in memory. The [shared runner](../../RunRawPlanner.m) applies the [method settings](../../protocol/selected_settings.json) and saves native status separately from subsequent scoring.

The indirect solver applies a damped Newton method to the canonical state and costate equations using a sparse LU factorization. It checks the full obstacle continuation and final barrier target. The initial steering is fixed. The terminal costate condition leaves terminal steering free.

Starting from the tracking solution, the planner gradually introduces the obstacle objective and then reduces the barrier parameter. Each loop permits up to 120 attempts within the stage budget. After a failed attempt the solver reduces the step and retries from the last successful iterate. Planning time includes these solves. The recorded totals were 22 solver calls on task 1 and 71 on task 9.
