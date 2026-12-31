# How to trace a result

Start with [the trial ledger](../results/trials400.json). A key consists of a planner, a case and a trial. Each planner contributes its entire registered block. All 12 tasks count, including failures. A timing covers the recorded call, with task-specific preparation charged once. The ranking pools the eligible results only after the eligibility checks.

## Which files produced a measurement?

The [release manifest](../results/release_manifest.json) records the source identity for each planner. The published comparison uses two measurement groups under the same vehicle, case geometry, controller, score, stage limits, settings and repeat schedule. The groups are assigned by planner, with no case-by-case or seed-by-seed selection.

| Group in `batches` | Inputs | How to check |
|---|---|---|
| `current` | All 360 WGRRT calls and all 12 BetaPark calls | The planner hashes and shared code refer to [the measured sources](../results/clock_sources.zip). The evaluator is distributed directly. |
| `archived` | 4,056 calls covering the other 48 planners | `results/measurement_inputs.zip` contains the exact measured files used in the hash checks, including the runner, case files, protocol, evaluation inputs and the 48 planner sources. |

Run `python verify_release.py --replay` in the repository root. [The source check](measurement_sources.py) reads the archived bytes without importing them. It recomputes the original file and directory hashes, checks the common settings, and binds every row to its group's run and planner hashes. For the 48 planners the two measurement archives agree on the executable planner code apart from a descriptive success message in StateRoadmap.

The [source map](clock_sources.json) binds the current tree to the measured source archive. The archive preserves the exact stage clock, including the first-solution cutoff used for eligible methods in the published comparison. Fresh calls use independent 100 s stage limits. The [full-budget experiment](../experiments/anytime/README.md) retains intermediate candidates and scores them separately. Its observations never replace the final outputs in the trial ledger. A checkout generated entirely from a new campaign has one source identity and one evaluator.

### Reading the file differences

| Files | What affects the comparison |
|---|---|
| `protocol/evaluated_methods.json`, `selected_settings.json`, `live_run.json` | The measured files retain the full registration used by the runner. The public registry defines the methods on this page. The comparison checks the repeat count and effective settings for each listed planner. The VPF settings include the final overrides from `planners/VPF/paper_limits.json`. |
| MATLAB entry points, `+cp`, CasADi worker | The distributed runner scopes dispatch to the listed methods, locates build products outside the source tree and checks file receipts on resume. The archived driver and its directory digest remain available for inspection. |
| `RunRawPlanner.m`, `scoring/fresh_batch.py` | New receipts record and check `serialized_mat_sha256`. Where that field is absent, use the measured source hash in the trial ledger and the portable copy hash in the [index](../results/evidence/portable_index.json). Archived inputs are for replay. Resume requires the original checkpoint from the same campaign. |
| `scoring/ExportSceneReferences.m` | The distributed exporter requires an explicit guidance clock. It checks solver progress on the selected TEB band and its vehicle limits. The recorded exporter used a broader progress check. |
| `scoring/evaluate.py`, `scoring/mesh_methods.json`, `scoring/spatial.py`, `scoring/submission.py` | The distributed adapters handle the registered meshes and search certificates. The measurement files include additional mesh extractors and a separate multi-leg timing branch. |
| `evaluation/+cpe/MakeReference.m` | Three internal arc-chain tags select the initializer clock. Other submitted circular paths use the execution reference clock. The measured adapter also recognizes tags unused by the released planners. |

The [Figure 10 experiment](../figures/frontiers/README.md) records successive candidates in 2,580 independent calls by 12 survey planners. Its 100 s clock starts with the active search or refinement stage. The first solution does not shorten that budget. The published comparison charges any separate preparation to planning time. Figure 10 uses the first scored candidate in each call as its reference, while Table II uses a task minimum from the benchmark tables.

## What a deadline return records

A `native_incumbent` is a saved complete candidate from the current call. A time limit can interrupt work before the routine writes its normal completion report. Treat missing fields as unavailable. In particular, do not infer zero expansions or zero improvement from a missing counter.

- BiRRT_HC, BiRRT_HCR and RRTStarConnect retained 360, 340 and 360 candidates at their deadlines. The saved paths alone do not identify tree sizes, rewiring counts or direct-connection hits. The remaining 20 BiRRT_HCR calls returned no solution on task 2.
- HJBA distinguishes the sampled states from branches collected by the deadline. The [method page](../planners/HJBA/README.md) gives the count distribution and the limits of the branch records.
- LaumondRS retained 331 candidates without full geometric and subdivision diagnostics. The first-stage record still contains the search evidence. LamirauxSmooth lacks shortcut details on tasks and trials 1/12, 10/2 and 11/22.
- WGRRT retains a path only after checking its complete swept footprint and final pose. The shortcut counters on a deadline return describe the saved state. Work interrupted after the last save need not appear in those counters.

## Interpretation and checks

`python results/interpretation.py` independently tallies the [coverage diagnostics](../results/interpretation.json). The two position limits of 0.05 m and the heading limit of 1 degree apply to open-loop admission. Applying the same window to the final physical pose here is a descriptive check only. No score, minimum or rank uses that diagnostic flag. The file also lists calls without a separate solver flag and compares charged and executed reversals on the same set of scored calls.

Run `python tests/check_stage_evidence.py` to check the GHATarget distances, effective search options, HJBA branch counts and saved WGRRT shortcuts directly in the public archives. For three examples of what discrete screening can miss, run `python tests/check_reference_witnesses.py`. For deterministic MATLAB checks of the deadline and spline boundary cases, run the following from the repository root after [setup](../SETUP.md).

~~~matlab
addpath('tests')
TestBetaParkSpacing
TestWGRRTDeadline
TestStageClock
~~~

To check the WGRRT paths in a full measurement, pass the extracted `native` directory to `TestWGRRTDeadline`. This checks the 360 trial identities and all returned paths, including their geometry and endpoints.
