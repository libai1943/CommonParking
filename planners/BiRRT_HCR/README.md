# BiRRT_HCR

The bidirectional tree uses a continuous curvature-rate steering function. [Method reference](https://doi.org/10.1109/IVS.2018.8500653).

From the [engine directory](../../SETUP.md), run one trial in MATLAB.

~~~matlab
SetupCommonParking();
[result, record] = Run_BiRRT_HCR(1, 1, fullfile(tempdir,'parking_raw'));
~~~

The arguments select the scene (1 through 12), trial and output directory. Use trial numbers 1 through 30. Omit the directory to return the result in memory. The [shared runner](../../RunRawPlanner.m) applies the [method settings](../../protocol/selected_settings.json) and saves native status separately from subsequent scoring.

The native steering code adapts [steering_functions](https://github.com/hbanzhaf/steering_functions/tree/79b9217697b681d953768ea0d95a9307bd312a0e). The adapted subset retains the [Apache-2.0 license](native/steering_functions/LICENSE), [notices](native/steering_functions/NOTICE) and [third-party terms](native/steering_functions/3rd-party-licenses.txt).
