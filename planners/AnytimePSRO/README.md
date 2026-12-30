# AnytimePSRO

Optimization within predefined spaces updates the incumbent parking trajectory. [Method reference](https://doi.org/10.1109/TVT.2025.3539446).

After each successful solve, the planner joins the previous path to the reversed new path and takes the absolute value of the signed polygon area. The registered stopping threshold is 3 m², with at most ten outer iterations within budget. All twelve recorded calls met this criterion after the first iteration, so they do not measure the effect of later iterations.

In a [configured MATLAB session](../../SETUP.md#run-one-planner), run from the repository root.

~~~matlab
SetupCommonParking();
[result, record] = Run_AnytimePSRO(1, 1, tempname);
~~~

The arguments select the scene (1 through 12), trial and output directory. Use trial 1. Omit the directory to return the result in memory. The [shared runner](../../RunRawPlanner.m) applies the [method settings](../../protocol/selected_settings.json) and saves native status separately from subsequent scoring.

[Source reference](https://github.com/libai1943/predefined-space-rapid-optimization/blob/38d8cadc9e8c0aadfc6e5a1e1c03235a57c281e2/NLP_PSRO.mod).
