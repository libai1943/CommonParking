# Reproducing the survey comparison

[CommonParking](../README.md) · [Method settings](../protocol/README.md) · [Evaluation](../scoring/README.md) · [Trial records](../results/trials400.json)

The [survey roster](roster.json) identifies 47 planners from the 167 studies reviewed in detail. It gives the study key, primary family and repetition count for each planner. This subset accounts for 4,392 of the 6,096 benchmark calls. All 73 planners can set a task's reference cost.

## Reproduce the tables

Run the following commands from the repository root with Python 3.12. Both scripts use the standard library.

~~~sh
python survey/audit.py
python survey/contrasts.py
python survey/contrasts.py --json
~~~

[The audit](audit.py) checks every trial key, repetition seed, planning clock and scoring decision. It recomputes the five cost terms, the reference for each task and every reported loss. It then compares the survey table, task means and coverage counts against [the unrounded results](results.json). To write a separate copy, run `python survey/audit.py my-results.json`.

[The comparisons](contrasts.py) report coverage for six families and task-level contrasts for the three represented by at least five implementations. The JSON output includes the contributing planners, unrounded medians, pairwise counts and the result of omitting each planner in turn.

## Read the survey results

Each deterministic planner receives one call per task. Each randomized planner receives 30. The open-loop checks determine `success`. The table averages planning time over **all calls**, including unsuccessful attempts. Planning time includes measured task-specific preparation as specified in the [timing inventory](../protocol/timing.json).

An admitted call receives a score when the executed vehicle has no contact. The `scored` flag records that decision. An execution with contact retains its open-loop outcome and diagnostic counts. Its execution time, cost components, total cost and loss are absent from the quality statistics. Residual position and heading errors at the final stop enter the [cost](../scoring/README.md#executed-score-and-aggregation) continuously.

For task *i*, the reference *Rᵢ* is the smallest cost *J* of any single scored call across all 73 planners. The loss of a scored call is 100 × (*J* − *Rᵢ*) / *Rᵢ* percent. For each planner, the table averages scored repetitions within a task and then gives each task with a score equal weight. A task without a score contributes no quality observation.

| Entry in results.json | Interpretation |
|---|---|
| `table_II` | `valid` counts admitted calls and `scored` counts scored calls. `tasks` and `scored_tasks` count tasks with at least one such call. `seconds` is mean planning time. |
| `case_means` | `solved` counts admissions. `closed_runs` and `stalled` count executions with contact and progress stalls. `contact_and_stall` records their overlap. `clear` counts contact-free runs. A contact-free early stop is scored at its actual stopping pose. `completed_clear` counts scored runs that finished without a watchdog stop. Quality fields appear only for tasks with scores. |
| `case_minima` | The twelve reference costs *Rᵢ*. |
| `coverage` | `complete` lists planners admitted on every call. `all_cases` lists those with a score on each task. `all_clear` lists those scoring on every call. |

Of the 4,392 calls in the survey subset, 4,151 passed admission. The controller completed 3,342 executions without contact and recorded contact on 809. There were no watchdog stops. A planner–task pair counts once if at least one repetition meets the specified condition.

## Six-family coverage and planning time

Planning time includes every attempt and all charged task-specific preparation. The last column gives the range of **planner means** in seconds, from the smallest to the largest mean over all calls of a planner. A single value describes one implementation. The range does not measure run-to-run variability.

| Primary family | Planners | Pairs admitted | Pairs scored | Planners scoring per task | Mean planning time range (s) |
|---|---:|---:|---:|---:|---:|
| Geometry and analytical construction | 7 | 83/84 | 79/84 | 5–7 | 0.496–13.570 |
| State-space sampling and search | 15 | 171/180 | 156/180 | 9–15 | 0.144–52.472 |
| Numerical optimization | 21 | 232/252 | 208/252 | 10–21 | 6.422–50.864 |
| Knowledge-based inference | 1 | 1/12 | 1/12 | 0–1 | 0.030 |
| Simulation | 2 | 16/24 | 13/24 | 0–2 | 5.923–6.633 |
| Learning | 1 | 12/12 | 12/12 | 1–1 | 5.530 |

## Compare the same task across families

For each task, the script takes a median across planner means within a family. Every planner has one vote, regardless of its repetition count. The planning comparison includes all calls. The execution comparison uses three groups.

| Group | Inclusion rule | Geometry | Search | Optimization |
|---|---|---:|---:|---:|
| `available` | At least one score on the current task | 5–7 | 9–15 | 10–21 |
| `all_cases` | At least one score on each of the 12 tasks | 5 | 7 | 8 |
| `all_clear` | A score on every call | 3 | 5 | 8 |

**Planning and execution.** Among these three families, geometry had the shortest median planning time on eleven tasks and search on one. On the same tasks the optimization group had the shortest median execution time under all three inclusion rules. The two clocks measure different activities. Planning times include rejected calls, whereas maneuver durations describe contact-free executions only.

**Coverage and loss.** Eight of the 21 optimization planners scored on every task. The median loss for the available optimization planners was the lowest of the three families on all twelve tasks. Requiring coverage of all tasks preserved that ordering but increased the mean of their twelve median losses from 61.78% to 86.88%. Task references are fixed in this comparison. The set of planners contributing to each median changes.

**Control effort.** The optimization group had the lowest median *E* on all twelve tasks under each inclusion rule. This result also held when excluding the reversal term and when omitting any one planner. Removing one planner at a time changed the number of tasks with the lowest median execution time to a range of 9–12 under `all_clear`. These comparisons describe the implementations tested, including the additions selected for coverage on these maps. Family membership alone does not establish the effect of a specific planning mechanism.

The recorded effort has three parts.

| Quantity | Field or calculation |
|---|---|
| ∫(a² + v²ω²) dt | `effort_integral` |
| ∫δ² dt | `steering_integral` |
| 5N | Five times `gear_changes`, using the signs of executed speeds with magnitude at least 0.01 m/s |

Here *a* is longitudinal acceleration, *v* is signed speed, *δ* is front-wheel angle and *ω* is its rate. `smoothness_cost` is their combined effort *E*. `effort_without_reversals` adds the two integral fields within each planner and task before taking the family median.
