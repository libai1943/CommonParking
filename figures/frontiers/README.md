# Figure 10 · Cost during search and refinement

[Vector figure](figure10.pdf) · [Candidate scores](candidates.csv.gz) · [Plot definitions](fullbudget/PLOT.md) · [Run the experiment](../../experiments/anytime/README.md)

The [experiment roster](../../experiments/anytime/roster.json) contains four geometric planners and eight sampling and search planners from the [survey](../../survey/roster.json). Each of the 12 tasks has 30 calls for each of seven randomized planners and one call for each of five deterministic planners. This gives **2,580 calls**. The planners record improvements in their own objectives. The evaluator runs after planning. Figure 10 measures the improvement available if a previous candidate can be retained.

<img src="figure10.png" width="510" alt="Figure 10. Best contact-free cost divided by the first score, against elapsed stage time up to 100 seconds. Shading shows variation across repeated calls.">

## Verify the count

[Download the call table](calls.csv) or run this command from the repository root with Python 3.12. The [verification script](audit_calls.py) uses only the standard library. It reads the [candidate ledger](candidates.csv.gz) and checks every row of the call table.

~~~sh
python -B figures/frontiers/audit_calls.py
~~~

1. Group candidates by `planner`, `case_id` and `trial`. Keep their order within the 100 s search or refinement stage. Use each candidate's closed-loop cost `J` if it passed admission and had no contact.
2. Count each call with at least two scores once. Of 2,580 calls, 422 had no score and 472 had just one. That leaves **1,686** comparisons.
3. Compare the **last scored** candidate with the lowest earlier score in that call, before constructing the frontier. In 458 of the 1,686 calls, the final candidate had no score. The comparison uses the most recent candidate that received one.

In [`calls.csv`](calls.csv), count the nonblank entries in `last_worse` for the denominator. Sum the entries for the numerator. A value of 1 means `last_scored_J > earlier_best_J`. This gives **1,201 / 1,686 = 71.23%**. The `_id` and `_s` columns identify the two candidates and their elapsed times in seconds. Use `--output ../calls.csv` to write a separate copy of the derived table.

### Planner selection

The experiment covers planners from the 167 representative studies that expose complete plans as they improve their own objective. The [roster](../../experiments/anytime/roster.json) fixes the twelve implementations and their repetitions. The [literature map](../../protocol/literature_map.csv) links the study keys to the source papers. A planner stays in the figure even when none of its calls has two scores.

| Planner | Study key | Calls per task | Calls | At least two scores | Last score higher |
|---|---|---:|---:|---:|---:|
| `BiRRT_HC` | A0007 | 30 | 360 | 214 | 52 |
| `CC_PRM` | A0064 | 30 | 360 | 295 | 177 |
| `LamirauxSmooth` | A0140 | 30 | 360 | 360 | 358 |
| `LaumondRS` | A0145 | 30 | 360 | 214 | 194 |
| `DirectMap` | A0188 | 1 | 12 | 9 | 8 |
| `GuoStrategy` | A0073 | 1 | 12 | 9 | 8 |
| `HJBA` | A0036 | 30 | 360 | 95 | 55 |
| `OSEHS` | A0028 | 1 | 12 | 0 | 0 |
| `PrAC` | A0016 | 1 | 12 | 8 | 2 |
| `RRTStarConnect` | A0130 | 30 | 360 | 223 | 153 |
| `StateRoadmap` | A0279 | 1 | 12 | 9 | 8 |
| `WGRRT` | A0298 | 30 | 360 | 250 | 186 |
| **All** | | **215** | **2,580** | **1,686** | **1,201** |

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

A call can improve on its first score and still end above its earlier minimum. For example, `BiRRT_HC` on task 1, trial 3, improved from 3,658.09 to 2,466.55 before finishing at 2,510.11.

The main [comparison tables](../../README.md#results-by-case) use separate calls and final outputs. Figure 10 candidates never enter the task minima, losses or rankings in those tables.

## Evidence and scope

Each row in [the ledger](candidates.csv.gz) identifies a planner, task and trial. The 86 calls without a candidate each have one row with a blank candidate identifier. For a candidate, `native_value` is the planner's objective, `stage_s` is its availability time and `source_sha256` identifies its native MAT file. `preparation_s` records a separate setup stage where applicable. Return times include cleanup. The evaluator records admission, contact frames and cost `J`. A blank cost means no score.

The ledger supports numerical reconstruction from recorded candidate scores. To generate native trajectories, references and controller evaluations locally, use the [capture and scoring workflow](../../experiments/anytime/README.md). Wall-clock limits and worker scheduling can change fresh results. The [timing records](timing.json) identify four candidates with extremely short movements. The candidate clock preserves their direction by including an interior speed sample. All four executions made contact and have no score.
