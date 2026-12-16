# Reproducing the survey comparison

[CommonParking](../README.md) · [Method settings and adaptations](../protocol/README.md) · [Scoring](../scoring/README.md) · [Trial records](../results/trials400.json)

The manuscript compares 30 implementations associated with the 167 studies reviewed in detail. [The roster](roster.json) identifies the paper key and primary family for each method. The remaining 13 methods contribute to the public benchmark and the per-task reference costs. They do not enter the manuscript's planner groups or task contrasts.

## Run the calculations

From the repository root, use Python 3.12. These two scripts use the standard library.

~~~sh
python survey/audit.py
python survey/contrasts.py
~~~

[The audit](audit.py) starts from all 5,736 calls. For each task it takes the lowest observed contact-free cost across 43 methods. It then selects the 4,188 calls associated with the 30 survey planners, reconstructs the clock sums, contact and final-pose penalties, tracking term, effort, cost and loss, and checks [all unrounded results](results.json). Supply another output filename to write the calculations separately.

[The contrast calculations](contrasts.py) print the paired slot results, HJBA timing, the distribution of execution times for HOPE on Case 9 and the matched, contact-free comparisons against HA*+CG. Each pair uses the same case. The printed task count is the denominator for that pair. Family membership describes the mechanism emphasized by the source paper. A method can use a separate path and speed stage, a joint stage, or both.

## Reading the results

| Entry | Interpretation |
|---|---|
| `table_II` | Raw values behind the manuscript table. `open_runs` counts submissions rejected for contact. `closed_runs` counts executions with contact after open-loop acceptance. |
| `case_means` | Planner-by-case counts and means. `solved` counts valid open-loop plans. `clear` also requires no executed contact. `clear_execution_s` is available only when at least one such run exists. |
| `coverage` | Methods with all calls admitted, those with all calls also contact-free and their task-level execution medians. An empty set has no median. |
| `HOPE_case9` | Counts, median and mean time through rest and maximum reversals, for admitted trials and for the contact-free subset. |

A table entry for planning averages all calls. Execution, effort and loss first average valid repetitions within a task and then assign equal weight to solved tasks. No terminal pass band is applied to tracked outcomes. The final pose contributes its full error to the score. Counts and timings apply to these tasks and implementations.

For independent integration of the HA*+CG speed and steering profiles, run `python scoring/check_cg.py`. For the release-wide checks and one command replay per planner, run `python verify_release.py --replay`. [The installation guide](../SETUP.md) covers fresh planning and tracking.
