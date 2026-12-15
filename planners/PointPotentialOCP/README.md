# PointPotentialOCP

The fixed-endpoint program evaluates signed point potentials with Hermite-Simpson dynamics. [Method reference](https://doi.org/10.1109/ROBOT.2001.933030).

From the [engine directory](../../SETUP.md), run one trial in MATLAB.

~~~matlab
SetupCommonParking();
[result, record] = Run_PointPotentialOCP(1, 1, fullfile(tempdir,'parking_raw'));
~~~

The arguments select the scene (1 through 12), trial and output directory. Use trial 1. Omit the directory to return the result in memory. The [shared runner](../../RunRawPlanner.m) applies the [method settings](../../protocol/selected_settings.json) and saves native status separately from subsequent scoring.

Build the C interface and MEX checks separately using [build_full.ps1](build_full.ps1). See [SETUP.md](../../SETUP.md) for the IPOPT library configuration.
