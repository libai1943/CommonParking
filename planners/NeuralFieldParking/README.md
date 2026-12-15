# NeuralFieldParking

Neural activity propagates on a pose lattice and guides successive vehicle motions. Yang and Meng (2003), Eqs. (10)-(13).

From the [engine directory](../../SETUP.md), run one trial in MATLAB.

~~~matlab
SetupCommonParking();
[result, record] = Run_NeuralFieldParking(1, 1, fullfile(tempdir,'parking_raw'));
~~~

The arguments select the scene (1 through 12), trial and output directory. Use trial 1. Omit the directory to return the result in memory. The [shared runner](../../RunRawPlanner.m) applies the [method settings](../../protocol/selected_settings.json) and saves native status separately from subsequent scoring.

Run PrepareNeuralTopology and CheckNeuralTopology once before timing this planner.
