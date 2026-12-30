# RTR_TTS

A continuous-curvature construction connects vehicle configurations in narrow spaces. [Method reference](https://doi.org/10.1155/2017/2521638).

Within the benchmark stage budgets, the registered settings allow up to 60 s for global guidance and 35 s for subdivision, with a limit of 1,800 subdivision calls. A feasible guide still requires a successful sequence of local connections.

In a [configured MATLAB session](../../SETUP.md#run-one-planner), run from the repository root.

~~~matlab
SetupCommonParking();
[result, record] = Run_RTR_TTS(1, 1, tempname);
~~~

The arguments select the scene (1 through 12), trial and output directory. Use trial numbers 1 through 30. Omit the directory to return the result in memory. The [shared runner](../../RunRawPlanner.m) applies the [method settings](../../protocol/selected_settings.json) and saves native status separately from subsequent scoring.
