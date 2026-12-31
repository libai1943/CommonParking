# Figure 10 · Cost during search and refinement

[Vector figure](figure10.pdf) · [Candidate scores](candidates.csv.gz) · [Plot definitions](fullbudget/PLOT.md) · [Run the experiment](../../experiments/anytime/README.md)

The [experiment roster](../../experiments/anytime/roster.json) contains four geometric planners and eight sampling and search planners from the [survey](../../survey/roster.json). Each of the 12 tasks has 30 calls for each of seven randomized planners and one call for each of five deterministic planners. This gives **2,580 calls**. The planners record improvements in their own objectives. The evaluator runs after planning. Figure 10 measures the improvement available if a previous candidate can be retained.

<img src="figure10.png" width="510" alt="Figure 10. Best contact-free cost divided by the first score, against elapsed stage time up to 100 seconds. Shading shows variation across repeated calls.">

## Reproduce the figure and the reported percentages

From the repository root, use Python 3.12 with NumPy and Matplotlib.

~~~sh
python -B figures/frontiers/reconstruct.py ../figure10
~~~

The script verifies the uncompressed ledger digest, study identifiers, trial counts, seeds, eligibility and published counts. It writes `cost-frontiers.pdf`, `cost-frontiers.png` and the four tables below. Use `--tables-only` to skip rendering. Font availability can affect the appearance of the exported figure.

| File | Contents |
|---|---|
| `summary.csv` | Coverage by planner, including calls with no score and tasks contributing to each curve |
| `frontier.csv` | 8,470 retained candidates with stage time, execution cost, first score and ratio |
| `curves.csv` | 8,481 time and quantile rows for the 12 curves |
| `frontier_groups.csv` | Counts for all calls, geometric construction (G), sampling and search (S), and individual planners |

## What the counts mean

Of 87,631 recorded candidates, 54,150 received a score. A call can have many scores. Of the 2,580 calls, 2,158 had a score and 1,311 improved on their first score. The 422 calls with no score contribute only to coverage.

| Group | Calls | At least one score | Improved on first score | At least two scores | Last score higher than an earlier score |
|---|---:|---:|---:|---:|---:|
| Geometric construction | 1,440 | 1,349 | 869 | 1,083 | 781 (72%) |
| Sampling and search | 1,140 | 809 | 442 | 603 | 420 (70%) |
| All | 2,580 | 2,158 | 1,311 | 1,686 | 1,201 (71%) |

The last column compares the **last scored candidate** with the lowest earlier score in the same call, before filtering the curve to retain improvements. Each call with at least two scores contributes once. The last candidate a planner returns may have no score. A call can both improve on its first score and end above its earlier minimum.

The main [comparison tables](../../README.md#results-by-case) use separate calls and final outputs. Figure 10 candidates never enter the task minima, losses or rankings in those tables.

## Evidence and scope

Each row in [the ledger](candidates.csv.gz) identifies a planner, task and trial. The 86 calls without a candidate each have one row with a blank candidate identifier. For a candidate, `native_value` is the planner's objective, `stage_s` is its availability time and `source_sha256` identifies its native MAT file. `preparation_s` records a separate setup stage where applicable. Return times include cleanup. The evaluator records admission, contact frames and cost `J`. A blank cost means no score.

The ledger supports numerical reconstruction from recorded candidate scores. To generate native trajectories, references and controller evaluations locally, use the [capture and scoring workflow](../../experiments/anytime/README.md). Wall-clock limits and worker scheduling can change fresh results. The [timing records](timing.json) identify four candidates with extremely short movements. The candidate clock preserves their direction by including an interior speed sample. All four executions made contact and have no score.
