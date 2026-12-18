# Reproducing the survey comparison

[CommonParking](../README.md) · [Method settings](../protocol/README.md) · [Scoring](../scoring/README.md) · [Trial records](../results/trials400.json)

The manuscript compares 30 planners from the 167 studies reviewed in detail. [The roster](roster.json) gives each study key, primary family and repetition count. The other 13 planners enter the public benchmark and can set a task's reference cost. The survey statistics use 4,188 of the 5,736 calls.

## Reading Table II with the public results

The paper groups its 30 implementations by planning mechanism. The [overall leaderboard](../README.md#overall-results) includes the same rows marked ○ and 13 additional rows marked ×. Both use the same [evaluator](../README.md#evaluator) and the same case references. The public tables order the entries by mean loss.

A call contributes to planning time and success whether it passes or fails admission. The execution columns summarize accepted plans, including any that make contact in simulation. The separate comparison of contact-free executions in Section IX-D uses the subsets reported by [contrasts.py](contrasts.py). On the leaderboard, Cases gives the number of tasks represented in each mean execution cost and loss.

## Run the calculations

From the repository root, run these commands with Python 3.12. Both scripts use the standard library.

~~~sh
python survey/audit.py
python survey/contrasts.py
~~~

[The audit](audit.py) checks every trial key against [the 43 planner entries](../results/methods.json). It recomputes planning time, all six execution cost terms, the reference cost for each task and every reported loss. It then selects the survey planners and checks the unrounded [table and coverage results](results.json). To write an independent copy, run `python survey/audit.py my-results.json`.

## Reading the results

| Entry | Interpretation |
|---|---|
| `table_II` | `valid` counts admitted plans. `open_runs` counts submissions with contact and `closed_runs` counts admitted plans with contact during execution. `seconds` averages planning time over every call, including failures. |
| `case_means` | `solved` counts admitted plans. `clear` counts these executions without contact. `stalled` counts early stops, which can occur with or without contact. `completed_clear` requires all segments to finish without contact. |
| `case_minima` | Each reference is the lowest cost of a completed, contact-free execution on that task across all 43 planners. |
| `coverage` | For each family, `complete` lists the planners admitted on every call. `all_clear` lists those that also completed every execution without contact. `all_clear_medians_s` gives their median execution time by task. An empty set has no median. |

A successful submission can still encounter contact or stop early during tracking. Both outcomes enter the table's execution time, effort and loss averages. We average admitted repetitions within a task and assign equal weight to solved tasks. The score charges the full final position and heading errors at rest. At a reversal, the vehicle stops and begins the next run from its actual pose and steering angle. If the vehicle remains at rest and the match barely advances, the controller can move the matched reference time forward by up to one tick, stopping at the next pause or reversal. The trial field `fixed_point_releases` records these adjustments, which leave the vehicle state unchanged. A watchdog stops a run if its elapsed time exceeds max(12 s, 4 × its reference duration + 5 s) before the terminal solve. See the [tracking protocol](../protocol/README.md#how-a-submitted-motion-is-executed) for the variable-duration stopping problem.

The survey uses the scored reversal count N (`gear_changes`) for effort. N counts changes in the signs of simulated speeds of magnitude at least 0.01 m/s. The trial records also report `executed_reversals`, which uses a numerical zero of 10⁻¹⁰ m/s. A short executed reversal can fall below the charge threshold. The [reference schedule](../scoring/README.md#gear-by-gear-feedback) preserves a path's native gear changes and uses the signed reference speed for a supplied trajectory.

[The contrast script](contrasts.py) reports two comparisons for each family and task. The fixed group contains planners that completed every call without contact. The available group includes any planner with at least one completed, contact-free execution on that task. Each planner contributes the mean of its completed, contact-free repetitions. The script prints the median across those planner means alongside the number of available planners. Family labels describe the primary planning mechanism of each study.

For release checks and replay, run `python verify_release.py --replay`. [The installation guide](../SETUP.md) covers fresh planning and tracking.
