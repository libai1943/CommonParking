# Implementations linked to the survey

[CommonParking](../README.md) · [Method settings](../protocol/README.md) · [Evaluation](../scoring/README.md) · [Trial records](../results/trials400.json)

The [survey roster](roster.json) lists the planners in this benchmark associated with the 167 studies reviewed in detail. It gives the study key, primary family and repetition count for each planner. All registered planners can set a task's reference cost.

## Reproduce the tables

Run the following commands from the repository root with Python 3.12. Both scripts use the standard library.

~~~sh
python survey/audit.py
python survey/contrasts.py
python survey/contrasts.py --json
~~~

[The audit](audit.py) checks every trial key, repetition seed, planning clock and scoring decision. It recomputes the five cost terms, the reference for each task and every reported loss. It then compares the survey table, task means and coverage counts against [the unrounded results](results.json). To write a separate copy, run `python survey/audit.py my-results.json`.

[The comparisons](contrasts.py) report coverage for the represented families and task-level contrasts between geometric methods, sampling and search, and numerical optimization. If a family lacks observations for a task, the corresponding comparison is marked unavailable. The JSON output includes the contributing planners, unrounded medians, pairwise counts and the result of omitting each planner in turn.

## Read the survey results

Each deterministic planner receives one call per task. Each randomized planner receives 30. The open-loop checks determine `success`. The table averages planning time over **all calls**, including unsuccessful attempts. Planning time includes measured task-specific preparation as specified in the [timing inventory](../protocol/timing.json).

An admitted call receives a score when the executed vehicle has no contact. The `scored` flag records that decision. An execution with contact retains its open-loop outcome and diagnostic counts. Its execution time, cost components, total cost and loss are absent from the quality statistics. Residual position and heading errors at the final stop enter the [cost](../scoring/README.md#executed-score-and-aggregation) continuously.

For task *i*, the reference *Rᵢ* is the smallest cost *J* of any single scored call across all registered planners. The loss of a scored call is 100 × (*J* − *Rᵢ*) / *Rᵢ* percent. For each planner, the table averages scored repetitions within a task and then gives each task with a score equal weight. A task without a score contributes no quality observation.

| Entry in results.json | Interpretation |
|---|---|
| `planner_means` | `valid` counts admitted calls and `scored` counts scored calls. `tasks` and `scored_tasks` count tasks with at least one such call. `seconds` is mean planning time. |
| `case_means` | `solved` counts admissions. `closed_runs` and `stalled` count executions with contact and progress stalls. `contact_and_stall` records their overlap. `clear` counts contact-free runs. A contact-free early stop is scored at its actual stopping pose. `completed_clear` counts scored runs that finished without a watchdog stop. Quality fields appear only for tasks with scores. |
| `case_minima` | The twelve reference costs *Rᵢ*. |
| `coverage` | `complete` lists planners admitted on every call. `all_cases` lists those with a score on each task. `all_clear` lists those finishing every call without contact or a progress stall. |

## Reading the coverage analysis

The [computed results](results.json) give counts per task, per method and per family. A task contributes to coverage if at least one of its calls meets the relevant condition. The controller records contact and early stopping separately. A contact-free early stop retains its measured terminal and tracking errors.

For each comparison with sufficient coverage, the analysis reports the task median across available methods, across methods with a score on each task and across methods with every execution complete and free of contact. The planning-time comparison uses all calls. A leave-one-method-out panel is unavailable if an omission would leave a family empty. The output lists those omissions explicitly. Reference costs remain fixed across panels.

All values in this directory refer to the current benchmark run and the [registered subset](roster.json). Each planner contributes its full set of registered attempts, including failed calls. These summaries describe the implementations in this distribution.
