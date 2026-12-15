# H_OBCA

Optimization-based collision avoidance enforces separation with dual variables. [Method reference](https://doi.org/10.1109/CDC.2018.8619433).

From the [engine directory](../../SETUP.md), run one trial in MATLAB.

~~~matlab
SetupCommonParking();
[result, record] = Run_H_OBCA(1, 1, fullfile(tempdir,'parking_raw'));
~~~

The arguments select the scene (1 through 12), trial and output directory. Use trial 1. Omit the directory to return the result in memory. The [shared runner](../../RunRawPlanner.m) applies the [method settings](../../protocol/selected_settings.json) and saves native status separately from subsequent scoring.

The [H-OBCA source](https://github.com/XiaojingGeorgeZhang/H-OBCA) is copyright (C) 2018 Alexander Liniger, Xiaojing Zhang and Atsushi Sakai, GPL-3.0-or-later. This adaptation uses MATLAB and AMPL. See also the [dual reformulation](https://doi.org/10.1109/TCST.2019.2949540).
