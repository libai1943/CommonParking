# RITP

Differential flatness supports iterative trajectory planning. [Method reference](https://doi.org/10.1016/j.robot.2024.104816).

From the [engine directory](../../SETUP.md), run one trial in MATLAB.

~~~matlab
SetupCommonParking();
[result, record] = Run_RITP(1, 1, fullfile(tempdir,'parking_raw'));
~~~

The arguments select the scene (1 through 12), trial and output directory. Use trial 1. Omit the directory to return the result in memory. The [shared runner](../../RunRawPlanner.m) applies the [method settings](../../protocol/selected_settings.json) and saves native status separately from subsequent scoring.

See the [source notices](3rd-party-licenses.txt) for the author material consulted. [Source reference](https://github.com/zhouhengli/RITP/tree/f044723475d7ee7d02ded596e763ed7c995ea842).
