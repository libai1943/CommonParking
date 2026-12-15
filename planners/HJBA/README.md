# HJBA

The planner uses Hamilton-Jacobi guidance and searches for a connecting maneuver. [Method reference](https://doi.org/10.1109/TVT.2026.3677282).

From the [engine directory](../../SETUP.md), run one trial in MATLAB.

~~~matlab
SetupCommonParking();
[result, record] = Run_HJBA(1, 1, fullfile(tempdir,'parking_raw'));
~~~

The arguments select the scene (1 through 12), trial and output directory. Use trial numbers 1 through 30. Omit the directory to return the result in memory. The [shared runner](../../RunRawPlanner.m) applies the [method settings](../../protocol/selected_settings.json) and saves native status separately from subsequent scoring.

The precomputed guidance files are supplied. See [SETUP.md](../../SETUP.md) for regeneration and parallel workers.
