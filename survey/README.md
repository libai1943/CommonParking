# Reproducing the survey comparison

[CommonParking](../README.md) · [Method settings](../protocol/README.md) · [Evaluation](../scoring/README.md) · [Trial records](../results/trials400.json)

The [survey roster](roster.json) identifies 30 planners from the 167 studies reviewed in detail. It gives the study key, primary family and repetition count for each planner. The survey uses 4,188 of the 5,736 benchmark calls. All 43 planners can set a task's reference cost.

## Reproduce the tables

Run the following commands from the repository root with Python 3.12. Both scripts use the standard library.

~~~sh
python survey/audit.py
python survey/contrasts.py
python survey/contrasts.py --json
~~~

[The audit](audit.py) checks every trial key, repetition seed, planning clock and scoring decision. It recomputes the five cost terms, the reference for each task and every reported loss. It then compares the survey table, task means and coverage counts against [the unrounded results](results.json). To write a separate copy, run `python survey/audit.py my-results.json`.

[The comparisons](contrasts.py) report coverage for six families and task-level contrasts for the three represented by at least five implementations. The JSON output includes the contributing planners, unrounded medians, pairwise counts and the result of omitting each planner in turn.

## Read Table II

Each deterministic planner receives one call per task. Each randomized planner receives 30. The open-loop checks determine `success`. The table averages planning time over **all calls**, including unsuccessful attempts. Planning time includes measured task-specific preparation as specified in the [timing inventory](../protocol/timing.json).

An admitted call receives a score when the executed vehicle has no contact. The `scored` flag records that decision. An execution with contact retains its open-loop outcome and diagnostic counts. Its execution time, cost components, total cost and loss are absent from the quality statistics. Residual position and heading errors at the final stop enter the [cost](../scoring/README.md#executed-score-and-aggregation) continuously.

For task *i*, the reference *Rᵢ* is the smallest cost *J* of any single scored call across all 43 planners. The loss of a scored call is 100 × (*J* − *Rᵢ*) / *Rᵢ* percent. For each planner, the table averages scored repetitions within a task and then gives each task with a score equal weight. A task without a score contributes no quality observation.

| Entry in results.json | Interpretation |
|---|---|
| `table_II` | `valid` counts admitted calls and `scored` counts scored calls. `tasks` and `scored_tasks` count tasks with at least one such call. `seconds` is mean planning time. |
| `case_means` | `solved` counts admissions. `closed_runs` and `stalled` count executions with contact and progress stalls. `contact_and_stall` records their overlap. `clear` counts contact-free runs. A contact-free early stop is scored at its actual stopping pose. `completed_clear` counts scored runs that finished without a watchdog stop. Quality fields appear only for tasks with scores. |
| `case_minima` | The twelve reference costs *Rᵢ*. |
| `coverage` | `complete` lists planners admitted on every call. `all_cases` lists those with a score on each task. `all_clear` lists those scoring on every call. |

Of the 4,188 survey calls, 3,954 passed admission. Of those, 807 made contact during execution and none stalled, leaving **3,147 scored calls**. A planner–task pair contributes to coverage if at least one repetition meets the stated condition.

| Primary family | Planners | Pairs admitted | Pairs scored | Planners scoring per task |
|---|---:|---:|---:|---:|
| Geometry and analytical construction | 5 | 60/60 | 56/60 | 4–5 |
| State-space sampling and search | 8 | 92/96 | 77/96 | 5–8 |
| Numerical optimization | 13 | 137/156 | 115/156 | 5–13 |
| Knowledge-based inference | 1 | 1/12 | 1/12 | 0–1 |
| Simulation | 2 | 16/24 | 13/24 | 0–2 |
| Learning | 1 | 12/12 | 12/12 | 1 |

## Compare the same task across families

For each task, the script takes a median across planner means within a family. Every planner has one vote, regardless of its repetition count. The planning comparison includes all calls. The execution comparison uses three groups.

| Group | Inclusion rule | Geometry | Search | Optimization |
|---|---|---:|---:|---:|
| `available` | At least one score on the current task | 4–5 | 5–8 | 5–13 |
| `all_cases` | At least one score on each of the 12 tasks | 4 | 4 | 3 |
| `all_clear` | A score on every call | 2 | 2 | 3 |

**Planning and coverage.** The geometric group had the shortest median planning time on all 12 tasks and scored on 56 of 60 planner–task pairs. Under `available`, it also had the longest median execution time and the most median reversals on all 12 tasks. Short planning time and short maneuver duration therefore lead to different choices in this comparison.

**Execution time.** Under `available`, the optimization group had the shortest median maneuver on every task. Search had the shortest median maneuver on every task under either fixed group. Across the 12 tasks, the mean of the per-task medians changed from 17.86 to 37.71 seconds for optimization when moving from `available` to `all_cases`. Only three of the thirteen optimization implementations produced a score on every task.

**Loss and task coverage.** Under `available`, optimization had the lowest median loss on all 12 tasks. Under `all_cases`, optimization led on seven tasks and search on five. Under `all_clear`, search led on all 12. The reference for each task stays fixed across these comparisons. The set of planners contributing to each median changes. Read a low mean loss together with how often the planner returned a plan and how many tasks supplied a score.

**Control effort.** The optimization group had the lowest median *E* on all 12 tasks in all three groups. The same ordering held after removing the reversal term and after omitting any one planner. The comparison keeps the original task references fixed when omitting a planner. The script counts a strict minimum only when one family has a lower median than both others. Pairwise counts give lower, equal and higher in that order.

The recorded effort has three parts.

| Quantity | Field or calculation |
|---|---|
| ∫(a² + v²ω²) dt | `effort_integral` |
| ∫δ² dt | `steering_integral` |
| 5N | Five times `gear_changes`, using the signs of executed speeds with magnitude at least 0.01 m/s |

Here *a* is longitudinal acceleration, *v* is signed speed, *δ* is front-wheel angle and *ω* is its rate. `smoothness_cost` is their combined effort *E*. `effort_without_reversals` adds the two integral fields within each planner and task before taking the family median. In `all_clear`, search and optimization had equal median *N* on every task. Optimization had the smaller median of the first integral and search the smaller median of the second on all 12 tasks. The first integral combines acceleration and speed-weighted steering rate, so it cannot identify either contribution separately.
