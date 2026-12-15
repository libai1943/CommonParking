# HOPE

The published SAC1 policy generates control primitives with a Reeds-Shepp connector. [Published policy](https://doi.org/10.1109/TITS.2025.3550417).

From the [engine directory](../../SETUP.md), run one trial in MATLAB.

~~~matlab
SetupCommonParking();
[result, record] = Run_HOPE(1, 1, fullfile(tempdir,'parking_raw'));
~~~

The arguments select the scene (1 through 12), trial and output directory. Use trial numbers 1 through 30. Omit the directory to return the result in memory. The [shared runner](../../RunRawPlanner.m) applies the [method settings](../../protocol/selected_settings.json) and saves native status separately from subsequent scoring.

The external [HOPE source](https://github.com/jiamiya/HOPE) and SAC1 weights are required. Follow the [setup instructions](../../SETUP.md) and check every file with CheckSource.py before running. The [license](LICENSE) accompanies this adapter.
