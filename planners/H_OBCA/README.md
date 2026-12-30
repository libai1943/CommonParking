# H_OBCA

The [hierarchical parking algorithm](https://doi.org/10.1109/CDC.2018.8619433) starts from a fresh hybrid A* search. Its timed path initializes the trajectory and the fixed-pose dual solve. The [dual separation formulation](https://doi.org/10.1109/TCST.2019.2949540) supplies the vehicle–obstacle constraints. We use the benchmark bicycle model and leave final steering free.

In a [configured MATLAB session](../../SETUP.md#run-one-planner), run from the repository root.

~~~matlab
SetupCommonParking();
[result, record] = Run_H_OBCA(1, 1, tempname);
~~~

The arguments select the scene (1 through 12), trial and output directory. Use trial 1. Omit the directory to return the result in memory. The [shared runner](../../RunRawPlanner.m) applies the [method settings](../../protocol/selected_settings.json) and saves native status separately from subsequent scoring.

The [H-OBCA source](https://github.com/XiaojingGeorgeZhang/H-OBCA) is copyright (C) 2018 Alexander Liniger, Xiaojing Zhang and Atsushi Sakai, GPL-3.0-or-later. MATLAB prepares the task, CasADi differentiates the [fixed-pose dual](dual_nlp.py) and [trajectory model](model_nlp.py), and IPOPT solves both with MA57.
