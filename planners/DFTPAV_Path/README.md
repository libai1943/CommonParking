# DFTPAV_Path

The spatial-temporal MINCO construction supplies a static parking path. [Method reference](https://doi.org/10.1109/TITS.2023.3315320).

From the [engine directory](../../SETUP.md), run one trial in MATLAB.

~~~matlab
SetupCommonParking();
[result, record] = Run_DFTPAV_Path(1, 1, fullfile(tempdir,'parking_raw'));
~~~

The arguments select the scene (1 through 12), trial and output directory. Use trial 1. Omit the directory to return the result in memory. The [shared runner](../../RunRawPlanner.m) applies the [method settings](../../protocol/selected_settings.json) and saves native status separately from subsequent scoring.

[Source reference](https://github.com/ZJU-FAST-Lab/Dftpav/tree/87f63ad2f67506e090b36eac38f5d247c51a330e

This).
