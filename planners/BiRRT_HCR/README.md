# BiRRT_HCR

The bidirectional tree uses a continuous curvature-rate steering function. [Method reference](https://doi.org/10.1109/IVS.2018.8500653).

The first attempt connects the two roots directly. A feasible connection starts the refinement clock. The registered steering parameters are σ = 1.5 and ρ = 16. Clearance checks use a maximum spacing of 0.04 m. The 0.08 m inflation radius affects the footprint cost grid and imposes no extra hard clearance.

Path ranking weights length, reversals, normalized curvature and mean footprint cost by 1, 2, 1 and 1, respectively. The curvature term integrates absolute curvature over the full path and divides by maximum curvature times path length. The footprint term averages cost over distance. A deadline return can omit final expansion and rewiring counts.

In a [configured MATLAB session](../../SETUP.md#run-one-planner), run from the repository root.

~~~matlab
SetupCommonParking();
[result, record] = Run_BiRRT_HCR(1, 1, tempname);
~~~

The arguments select the scene (1 through 12), trial and output directory. Use trial numbers 1 through 30. Omit the directory to return the result in memory. The [shared runner](../../RunRawPlanner.m) applies the [method settings](../../protocol/selected_settings.json) and saves native status separately from subsequent scoring.

The native steering code adapts [steering_functions](https://github.com/hbanzhaf/steering_functions/tree/79b9217697b681d953768ea0d95a9307bd312a0e). The adapted subset retains the [Apache-2.0 license](native/steering_functions/LICENSE), [notices](native/steering_functions/NOTICE) and [third-party terms](native/steering_functions/3rd-party-licenses.txt).
