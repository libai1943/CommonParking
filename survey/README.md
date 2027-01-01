# Implementations linked to the survey

[CommonParking](../README.md) · [Method settings](../protocol/README.md) · [Evaluation](../scoring/README.md) · [Trial records](../results/trials400.json)

The [survey roster](roster.json) lists the planners in this benchmark associated with the 167 studies reviewed in detail. It gives the study key, primary family and repetition count for each planner. All registered planners can set a task's reference cost.

The 38 planners in Table II made 3,588 calls. Of the 3,405 admitted plans, 775 led to contact and 2,630 received scores. The [Figure 10 experiment](../figures/frontiers/README.md) uses separate calls by 12 of these planners. Its candidates have no effect on Table II.

## Accepted paper

**[A Survey of Motion Planning Methods in Automated Parking: Methodologies, Benchmarks, and Future Perspectives](accepted-manuscript.pdf)**

Bai Li, Xiaohan Yang, Zhijiang Shao, Li Li, Youmin Zhang, and Yaonan Wang

*[IEEE Transactions on Systems, Man, and Cybernetics: Systems](https://www.ieeesmc.org/publications/transactions-on-smc-systems/)* accepted the paper for publication on 26 December 2026. The authors submitted it on 11 October 2026 and revised it on 18 and 24 December 2026.

[Download the Author Accepted Manuscript](accepted-manuscript.pdf?raw=1) · [Literature and validation records](https://github.com/libai1943/AutomatedParkingSurveyLog)

This PDF precedes IEEE copyediting and typesetting. The repository's software license does not extend to the article. See [IEEE's article sharing policy](https://journals.ieeeauthorcenter.ieee.org/become-an-ieee-journal-author/publishing-ethics/guidelines-and-policies/post-publication-policies/).

## Reproduce the tables

Run the following commands from the repository root with Python 3.12. These scripts use the standard library.

~~~sh
python survey/audit.py
python survey/paper_metrics.py
python survey/contrasts.py
python survey/contrasts.py --json
~~~

[The audit](audit.py) checks every trial key, repetition seed, planning clock and scoring decision. It recomputes the five cost terms, the reference for each task and every reported loss. It then compares the survey table, task means and coverage counts against [the unrounded results](results.json). To write a separate copy, run `python survey/audit.py my-results.json`.

[The comparisons](contrasts.py) report coverage for the represented families and task-level contrasts between geometric methods, sampling and search, and numerical optimization. If a family lacks observations for a task, the corresponding comparison is marked unavailable. The JSON output includes the contributing planners, unrounded medians, pairwise counts and the result of omitting each planner in turn.

## Family comparisons in Section IX-C

[Reproduce the paper metrics](paper_metrics.py) from the audited trials. Planning time and success are means of planner means, so a randomized method has the same weight as a deterministic method. For execution quality, average each planner's scored repetitions within each task first. Compute control effort and Loss as medians across the contributing planners on a task, then average the 12 task medians.

| Family | Planners | Mean planning time (s) | Mean success | Mean of task medians for effort | Without reversal term |
|---|---:|---:|---:|---:|---:|
| Geometric construction | 7 | 2.63 | 92.4% | 51.8 | 27.4 |
| Sampling and search | 14 | 7.51 | 94.5% | 32.1 | 19.6 |
| Numerical optimization | 17 | 6.86 | 97.1% | 21.8 | 11.4 |

The script evaluates all 38 single omissions and 703 pair omissions. The shortest mean planning time and the lowest average task-median effort remain with the same families in all 741 comparisons. The ordering by success rate can change.

### Maneuver duration and coverage

The duration comparison that changes order uses **arithmetic means across planners within a task**. The table shows both statistics in seconds, averaged equally across the twelve tasks. The figures in each cell are the mean of task means followed by the mean of task medians.

| Coverage | Planners | Geometric construction | Sampling and search | Numerical optimization |
|---|---:|---:|---:|---:|
| Available scores on each task | 38 | 49.13 / 35.26 | 25.05 / 24.07 | 21.12 / 17.32 |
| A score on every task | 18 | 58.20 / 43.50 | 26.00 / 25.49 | 26.87 / 20.96 |
| A score on every call | 15 | 51.25 / 43.31 | 26.20 / 25.43 | 26.87 / 20.96 |

The 15 planners scored on every call also finished without a watchdog stop. Their membership coincides with `all_clear` in this dataset. Compare `duration_mean_s` with `duration_median_s` in the script output.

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
