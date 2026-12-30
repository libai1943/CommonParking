# ArtRef

The artificial-reference controller solves coupled actual and artificial trajectory problems without a hard terminal pose constraint. [Method reference](https://doi.org/10.1109/TASE.2026.3680207).

After [setup](../../SETUP.md), run one deterministic trial from the repository root in MATLAB.

~~~matlab
SetupCommonParking();
[result, record] = Run_ArtRef(1, 1, tempname);
~~~

The desired motion uses a fresh hybrid A* search path, stretched in time by a factor of 3.55 with 18 intervals reserved for a terminal hold. The planner runs 400 receding-horizon solves with 24 prediction steps each. The 400 resulting states span 399 intervals. The common controller then tracks this reference in an independent simulation for scoring.

The two error terms in Eq. (7) compare the actual motion with the artificial reference and the artificial reference with the desired motion. Each solve bounds changes in speed and steering and uses separating lines with a 0.007 m gap beyond the common planning envelope. Initial speed and steering are zero. Final steering is free.

Set `COMMONPARKING_PYTHON` to the Python executable with CasADi, NumPy and SciPy. Set `COMMONPARKING_HSL` to the absolute path of the HSL library providing MA57. Use `COMMONPARKING_HSL_DEPS` for additional dependency directories. The launcher uses a separate working directory per call. The second stage includes interpreter startup and all rolling solves. Every solve must succeed with a finite result and a maximum residual of at most 1e-6.
