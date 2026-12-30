# HA_CG

A hybrid A* search constructs a path for conjugate-gradient smoothing. [Method reference](https://doi.org/10.1177/0278364909359210).

A coarse pass supplies fixed anchors for a finer grid. Either pass can retain the input when a proposed update fails geometric checks or leaves the grid effectively unchanged. To assess the amount of smoothing, read the displacement and returned-input diagnostics alongside the acceptance flag. Reconstruction and timing follow the smoothing passes.

In a [configured MATLAB session](../../SETUP.md#run-one-planner), run from the repository root.

~~~matlab
SetupCommonParking();
[result, record] = Run_HA_CG(1, 1, tempname);
~~~

The arguments select the scene (1 through 12), trial and output directory. Use trial 1. Omit the directory to return the result in memory. The [shared runner](../../RunRawPlanner.m) applies the [method settings](../../protocol/selected_settings.json) and saves native status separately from subsequent scoring.

The MATLAB adaptations of the Reeds-Shepp formulas derive from the steering_functions code and OMPL. See [LICENSE](licenses/LICENSE), [NOTICE](licenses/NOTICE) and [third-party licenses](licenses/3rd-party-licenses.txt).
