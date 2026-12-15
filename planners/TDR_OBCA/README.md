# TDR_OBCA

Temporal and dual initialization precede the reformulated collision-avoidance program. He et al., [TDR-OBCA](https://ieeexplore.ieee.org/document/9483020), ACC, 2021.

From the [engine directory](../../SETUP.md), run one trial in MATLAB.

~~~matlab
SetupCommonParking();
[result, record] = Run_TDR_OBCA(1, 1, fullfile(tempdir,'parking_raw'));
~~~

The arguments select the scene (1 through 12), trial and output directory. Use trial 1. Omit the directory to return the result in memory. The [shared runner](../../RunRawPlanner.m) applies the [method settings](../../protocol/selected_settings.json) and saves native status separately from subsequent scoring.
