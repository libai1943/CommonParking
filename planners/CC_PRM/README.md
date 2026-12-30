# CC_PRM

The roadmap connects sampled vehicle poses with continuous-curvature steering. [Method reference](https://doi.org/10.1109/TRO.2004.833789).

We use the continuous-curvature steering law as a local connector in a directed probabilistic roadmap. Its edges can include reverse motion. The source paper illustrates its roadmap with forward motion and uses Ariadne’s Clew Algorithm for reversing maneuvers. Combining this steering law with a reversible roadmap is our adaptation.

In a [configured MATLAB session](../../SETUP.md#run-one-planner), run from the repository root.

~~~matlab
SetupCommonParking();
[result, record] = Run_CC_PRM(1, 1, tempname);
~~~

The arguments select the scene (1 through 12), trial and output directory. Use trial numbers 1 through 30. Omit the directory to return the result in memory. The [shared runner](../../RunRawPlanner.m) applies the [method settings](../../protocol/selected_settings.json) and saves native status separately from subsequent scoring.

The native steering code adapts [steering_functions](https://github.com/hbanzhaf/steering_functions/tree/79b9217697b681d953768ea0d95a9307bd312a0e). The adapted subset retains the [Apache-2.0 license](native/steering_functions/LICENSE), [notices](native/steering_functions/NOTICE) and [third-party terms](native/steering_functions/3rd-party-licenses.txt).
