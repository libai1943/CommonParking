# Cost improvement on a 100-second search clock

These curves measure how much a planner can improve its **own** first scored
candidate within one call. The evaluator assigns costs offline. Retaining
earlier candidates in this analysis does not give a planner access to those
costs during search. The [Figure 10 experiment](../README.md) uses a different
time origin and different stopping rules. Keep its data separate.

## Rebuild

Run these commands from this directory using Python with NumPy and Matplotlib.

~~~shell
python test_plot.py
python plot.py candidates.csv output
~~~

The plot and all three tables cover **13 planners from the 167 studies reviewed
in detail**. Eight randomized planners run 30 times per task, and five
deterministic planners run once. Across 12 tasks this gives **2,940 calls**.
The plotter checks the paper IDs and DOIs against the
[literature map](../../../protocol/literature_map.csv) and the
[survey membership flags](../../../results/methods.json) before aggregation.
It accepts the full experiment CSV or a CSV containing only the survey calls,
including gzip-compressed files.

Include a row for each pending survey call. The plotter checks the
case and trial keys in every preview. Use `--final` when all 2,940 survey
calls have been evaluated. Calls without an eligible score still count
toward completion.

## Input

The required CSV fields are

~~~text
planner,case_id,trial,status,candidate,stage_s,admitted,contact_frames,J
~~~

- A call is identified by planner, case and trial. Cases and trials start at
  one. The optional `expected_trials` column specifies 1 or 30 per case.
  Final plots check the count against the registration when available.
- Each row describes one candidate. Use increasing positive indices and the
  actual elapsed time in seconds from the start of the active search stage.
  The clock includes time to the first solution and excludes offline scoring.
  Keep the last five fields empty for a call without any candidate.
- Give all rows in a call the same status. Only `complete` calls contribute
  to the analysis. Counts of `pending`, `running` and `error` calls appear in
  the summary. Mark a call complete only after scoring has finished.
- Rejected candidates have `admitted=0` and blank contact and score fields.
  An admitted candidate has `admitted=1` and a nonnegative contact count.
  Only zero-contact executions have a positive cost `J`. Additional columns
  such as the random seed and internal planner objective are preserved in
  the input and do not determine the external frontier.

## Computation

1. Discard times beyond 100 seconds and candidates without a score.
   The first remaining score in the call is its baseline, J₀. Keep a later
   candidate only if its cost is strictly lower than every earlier score.
   If timestamps coincide, retain the cheaper candidate at that time.
   The recorded first score still defines J₀.
2. The per-call ratio is the lowest available score divided by J₀. A single
   scored candidate counts as no improvement. Completed calls without any
   score have no ratio and are counted separately.
3. Keep the same set of eligible calls at all budgets. For aggregation only,
   an eligible call whose first score is still in the future contributes
   zero improvement, a factor of one. This convention prevents a late
   arrival from raising the aggregate. It gives that call **no score** at
   the earlier time. No curve starts before its first actual score.
   A horizontal extension to 100 s retains the best observed value and
   implies neither a new observation nor continuous computation.
4. At each budget compute the 25th percentile, median and 75th percentile
   **within each task** across its eligible trials. Take the equal-weight
   geometric mean across tasks separately for each statistic. This uses all
   scored calls and gives each task the same weight regardless of its trial
   count. The solid line is the geometric mean of the task medians.
5. The shading spans the geometric means of the within-task lower and
   upper quartiles. With a single eligible
   trial a task contributes that same ratio to all three statistics. Until
   two trials in a task have scores, its contribution to each boundary
   equals its median. Bounds stay blank until at least one task has two
   such trials. Deterministic planners therefore have no band. This region
   describes repeat variability, without pooling different tasks or
   estimating a confidence interval. On partial data, the eligible set can
   change between updates.

The horizontal axis shows actual seconds at positions log(1 + t / 0.01).
The transform expands short intervals near zero. Markers identify the last
decrease in the median or the first observation on a flat curve. A value of
0.8 represents a 20% reduction. A value of 1 indicates no improvement yet.
Compare the relative improvements alongside coverage. These ratios cannot
rank absolute parking quality across methods.

## Outputs

- `frontier.csv` contains only actual non-dominated observations with their
  original candidate numbers, elapsed times, J, J₀ and J/J₀.
- `curves.csv` contains the quartiles and median at each event time and the
  100 s endpoint. `already_scored` counts calls with a score at that time.
  `eligible` counts calls with a score anywhere inside the budget.
- `summary.csv` distinguishes completed calls with zero, at least one, or at
  least two scores. It also reports how many calls improved and how many
  candidate timestamps exceeded the budget. A blank ratio means that no
  eligible call was available. In both tables `repeated_cases` counts tasks
  with at least two scored trials at the reported time.
- `fullbudget.pdf` and `fullbudget.png` show the same curves in vector and
  raster form.
