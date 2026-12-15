# CommonParking

**43 planners · 12 parking cases · 5,736 timed attempts**

[Download the comparison workbook](results/CommonParking.xlsx?raw=true) · [Scoring rules](scoring/README.md) · [Planner setup](SETUP.md) · [Trial records](results/trials400.json) · [Method sources](results/methods.json)

CommonParking compares low-speed parking planners on fixed vehicle geometry and obstacle maps. Each implementation has a [planner folder](planners), a common MATLAB entry point and a source publication. The release includes the submitted-configuration checks, a shared tracking simulation and the inputs needed to replay one example per planner.

## Read the results

The **Summary** sheet reports success rate, mean planning time and mean relative loss. It also gives each method's family, its contribution, the publication and DOI. **○** marks a method with at least one source among the 167 studies discussed in the survey. **×** marks a method whose sources occur only in the wider collection of 805. All 43 methods have a source in that collection.

The twelve case sheets show the cost breakdown, each case's lowest observed cost and individual attempts. The [machine-readable records](results/trials400.json) include collision counts, denominators, raw cost inputs, solver status and elapsed time. The recorded planning calls and NMPC commands are reused for scoring. Replay and postprocessing time are excluded from planning time.

| Summary measure | Calculation |
|---|---|
| Success rate | Valid plans divided by all attempts. Each of 28 deterministic methods has 12 attempts. Each of 15 stochastic methods has 360, with 30 trials per case. |
| Mean planning time | Arithmetic mean of the recorded seconds across all attempts, including failures and timeouts. |
| Mean relative loss | For each valid attempt, compute 100 × (cost / lowest valid cost in the same case − 1). Average within each case and then equally across cases with a valid plan. Zero loss counts. The coverage column gives the number of cases contributing to this mean. |

The reference is the best **observed** valid cost for each case in this release. A method that solves fewer cases has a different loss denominator. Read mean loss alongside coverage and success rate. Missing costs remain blank. A collision adds cost and leaves the completion flag unchanged.

## Check the records

Use Python 3.12 from the repository root. Verification of saved commands needs NumPy and SciPy. Fresh NMPC runs also need CasADi with IPOPT.

~~~sh
python -m pip install -r scoring/requirements.txt
python verify_release.py
python verify_release.py --replay
python scoring/aggregate.py
~~~

The first check verifies file hashes, the planner registry, every trial identifier, each cost component, the case minima and the resulting losses. The replay check integrates the stored control signals for [43 individual examples](results/examples) at steps of at most 1 ms and checks their scores against the trial records. To inspect one example, run the following command. Append `--retrack` to solve the tracking problem again.

~~~sh
python scoring/evaluate.py results/examples/LIOM_01_01.mat
~~~

## Run a planner

Follow [SETUP.md](SETUP.md) for MATLAB, external solvers, compiled modules, policy weights and preprocessing. In a fresh MATLAB session at the repository root, run one trial and prepare its scoring input.

~~~matlab
[result, receipt] = RunAndExport('GuidanceRules',1,1,'runs');
~~~

From the same directory, use Python to score the returned plan and save a replay file.

~~~sh
python scoring/evaluate.py runs/receipts/GuidanceRules_01_01.json --archive runs/example.mat --out runs/score.json
~~~

For all prescribed trials, use a separate output folder. First run the MATLAB commands, then the Python command.

~~~matlab
RunReconditioned('protocol/evaluated_methods.json','runs/full/native','plan');
ExportBatch('runs/full');
~~~

~~~sh
python scoring/batch.py runs/full
~~~

The batch writes new trial records and a summary inside `runs/full`. The [repeat counts](protocol/evaluated_methods.json) and [method settings](protocol/selected_settings.json) apply to all twelve cases. The settings were adapted on these cases. Reported outcomes describe these implementations and conditions. An optimizer, CPU, numerical library or random stream change may alter a rerun.

See the [license](LICENSE) and the component notices in the planner folders.
