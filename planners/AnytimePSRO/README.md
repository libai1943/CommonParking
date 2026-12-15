# AnytimePSRO

Optimization within predefined spaces updates the incumbent parking trajectory. [Method reference](https://doi.org/10.1109/TVT.2025.3539446).

From the [engine directory](../../SETUP.md), run one trial in MATLAB.

~~~matlab
SetupCommonParking();
[result, record] = Run_AnytimePSRO(1, 1, fullfile(tempdir,'parking_raw'));
~~~

The arguments select the scene (1 through 12), trial and output directory. Use trial 1. Omit the directory to return the result in memory. The [shared runner](../../RunRawPlanner.m) applies the [method settings](../../protocol/selected_settings.json) and saves native status separately from subsequent scoring.

[Source reference](https://github.com/libai1943/predefined-space-rapid-optimization/blob/38d8cadc9e8c0aadfc6e5a1e1c03235a57c281e2/NLP_PSRO.mod).
