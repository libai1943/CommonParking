# Cost improvement during planning

This experiment records complete plans when a planner improves its own objective. The evaluator runs afterward. Its score never guides the search. These runs are separate from the main benchmark tables.

## Run on Windows

Use the [benchmark prerequisites](../../SETUP.md) and open PowerShell in the repository root. The launcher calls the standard preflight, builds the native modules, runs a sequential MATLAB queue and invokes [score.py](score.py) with `--plot`. Use a new directory outside the checkout.

~~~powershell
.\experiments\anytime\run.ps1 -Output ..\parking-anytime -Interactive
~~~

For unattended use, set the paths described in [SETUP.md](../../SETUP.md) or pass `-Python`, `-MatlabRoot`, `-Hsl`, `-HslDeps` and `-Zig` as needed. Omit `-Interactive`. The output path defaults to a time-stamped sibling of the checkout.

~~~powershell
# Print the queue without building, writing files or starting MATLAB.
.\experiments\anytime\run.ps1 -ListOnly

# Run one call. Omit -Trial for all repeats and -CaseId for all 12 cases.
.\experiments\anytime\run.ps1 -Output ..\parking-test -Planner BiRRT_HC -CaseId 3 -Trial 1

# Keep that call and finish the full queue. Workers affect offline scoring only.
.\experiments\anytime\run.ps1 -Output ..\parking-test -Resume -Workers 2
~~~

The [Figure 10 roster](roster.json) specifies 30 calls per task for each of seven randomized planners and one for each of five deterministic planners. The twelve planners make **2,580 calls** over 12 tasks. The queue checks the [benchmark registry](../../protocol/evaluated_methods.json) and [survey roster](../../survey/roster.json). For one-based case and trial indices the seed is `261210000 + 100 × case_id + trial`.

To pause after the current call, create an empty `calls\STOP` file in the output directory. Completed calls still go through offline evaluation. Remove the file before resuming. Keep the output in place because receipts reference the raw files by absolute path. Use the same checkout and toolchain with `-Resume`. Repeat the selection flags to resume a subset, or omit them to run every outstanding call.

[CaptureQueue](CaptureQueue.m) skips calls with `ready.json`. The scorer reuses existing `scores.json` files. An incomplete call directory blocks capture. Inspect its log and move only that incomplete directory outside `calls` before retrying. If a crash leaves `anytime.lock`, verify that the previous launcher, MATLAB and scoring processes have exited before removing the lock. Each launch keeps its queue, capture log and copies of any previous summary outputs under `logs`.

## Interpreting the figure

The horizontal axis measures elapsed wall time in the active search or refinement stage, including the time to obtain the first plan. Its limit is **100 s**. If the method has a separate preparatory stage, that stage has its own 100 s limit. The record reports this time as `preparation_s`. Add it to `stage_s` for the total planning time to a particular candidate. Finite branches can run out and solvers can converge early. The plot carries the last best value to the time limit without making the planner wait.

The first complete path does not change the deadline. The following rules apply when capturing improvements.

* OSEHS reserves time for finer step factors until it finds a connection. After a connection, the active search can use all remaining stage time. It can finish earlier if the queue empties, its best open priority exceeds the incumbent cost, or it reaches a node or expansion limit.
* HJBA sends at most 20 connected states to the local pool. All branches share the same 100 s search deadline, including time spent waiting for a worker. The capture run removes the separate 60 s and 15,000-expansion cutoffs. Search ends once all branches have finished or the stage expires. The guidance stage has its own 100 s budget.

The capture clock measures when the client has a complete candidate ready for evaluation. Only candidates available by 100 s are eligible. The recorded return time includes any subsequent cancellation and cleanup. A flat tail records the last eligible cost and does not establish that the solver was active at every later time.

[CaptureCall](CaptureCall.m) saves each complete native improvement and its timestamp. The [standard evaluator](../../scoring/README.md) screens each output and simulates tracking of admitted plans. Rejected plans and executions with contact retain their records but have no score. For each call with a score, the frontier keeps only strictly lower costs as time advances. The vertical value is the best cost so far divided by that call's first eligible cost. A ratio of 0.9 represents a 10% reduction.

The [plotter](../../figures/frontiers/fullbudget/plot.py) computes the median and quartiles across eligible trials within each case, then takes an equal-weight geometric mean across cases. Before its first score, an eligible trial contributes a ratio of one. Calls with no score appear in the coverage counts only. Shading spans the 25th to 75th percentiles where repeated observations are available.

[ExportTimedCandidates](ExportTimedCandidates.m) uses the [candidate reference clock](timing/+cpe/CircularPathClock.m) only after planning. For a circular motion phase with zero speed at both ends and no interior time sample, this clock adds a midpoint so the direction of travel is observable. All other samples are preserved. The ordinary planner and evaluator paths are restored before the next call.

The output directory contains native MAT files, receipts and scores under `calls/`, the candidate ledger in `candidates.csv`, and the curves and tables under `figure/`. A partial run includes the pending call keys and plots completed calls with scores. For the [published Figure 10](../../figures/frontiers/README.md), reconstruct the figure directly from the archived ledger.
