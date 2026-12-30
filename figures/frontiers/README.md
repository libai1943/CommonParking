# Time and cost after the first scored candidate

Figure 10 uses a separate instrumented experiment. The planner records complete
candidates during a single call. The evaluator scores them after the clock stops.
The main benchmark tables contain final results from other calls. Their times
and costs cannot reconstruct these curves. The curves do not contribute to any
case minimum, loss or ranking.

## Reproduce the curves

From this directory, run the following command with Python 3.12 and NumPy.

~~~shell
python reconstruct.py output
~~~

The script writes all 4,990 time and quantile rows to `curves.csv` and per-planner
statistics to `summary.csv`. Add `--plot` with Matplotlib installed to draw
`frontiers.pdf`. This reproduces the numerical analysis from the candidate scores.
It does not rerun searches or vehicle simulations. The compact archive contains
no candidate trajectories or controller commands.

## What was recorded

`candidates.csv.gz` contains 14,870 candidate records for the twelve curves.
The experiment used 12 tasks. DirectMap, StateRoadmap and GuoStrategy each
ran once per task. The other nine methods each ran 30 times per task.
Of 3,276 calls, 196 have an empty candidate field because they yielded no
snapshot. A total of 1,010 calls yielded at least two scores within the budget.
[CPRM](https://doi.org/10.1109/IROS.2001.973333) and CC-PRM are distinct
methods. The CPRM observations belong to this experiment alone.

- `planner`, `case_id`, `repeat` identify a call. The seed was
  `261210000 + 100 * case_id + repeat` with both indices starting at one.
  `candidate` is the snapshot index within the call.
- `stage_s` measures elapsed time on the active search clock. Preparation and
  offline scoring are outside this clock. For repeated runs, `first_solution_s`
  records the planner's first solution time. The snapshot time can differ
  slightly from the time the planner signaled a solution. For the three
  single-run methods it is the first snapshot time. `deadline_s` is the
  smaller of 100 seconds and twice the first solution time, or 100 seconds
  when no solution was recorded. Snapshots after the cutoff stay in the file
  for inspection. The analysis excludes them.
- `native_metric` and `native_value` give the stored planner objective where
  available. These are `native_cost` for HC-BiRRT* and CC-PRM, `selected_cost`
  for TEB and `criterion` for the three single-run methods. Blanks indicate
  no such scalar in the extracted records. The script never substitutes
  path length or a closed-loop score for an internal objective.
- `admitted` indicates open-loop admission. `contact_frames` is blank for
  rejected candidates. `J` is the recorded closed-loop cost and is available
  only for admitted candidates with zero contact frames.

## How to read the curves

Each call starts at its first in-budget scored candidate. At every later
time, divide the lowest score seen so far by this first score. A ratio of
0.8 means a 20% reduction. Keep the last best ratio when a call has no
further observations. This keeps the eligible calls fixed at all budgets.
For each repeat index, take the geometric mean across eligible tasks, then
take the median and quartiles across repeat indices. Bands show the middle
50% where at least two repeat indices contribute. Each curve ends at the
last eligible candidate time for that method. Tick labels are elapsed seconds
at positions log10(1 + elapsed / 0.0001).

The statistics describe within-call improvements. They compare each method
with its own starting cost on its own eligible tasks. They cannot establish
a ranking by absolute performance. A planner never observes the offline
scores during the search.

- `t50_s` and `t90_s` mark the first times the median curve reaches 50% and
  90% of its final reduction. They are blank when the curve is flat. WGRRT
  reached these fractions after 2.2541 s and 15.2129 s. DirectMap reached
  90% after 0.01584 s.
- `last_worse` counts calls where the last eligible score exceeds the first.
  `last_worse_lower_native` counts those for which the recorded internal
  objective also fell. StateRoadmap showed this combination on seven of its
  nine eligible tasks. This explains why retaining earlier candidates can
  matter even when the internal objective improves.
