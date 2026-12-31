# Running CommonParking

[Cases and scores](README.md) · [Planner parameters](protocol/README.md) · [Paper-to-code index](protocol/literature_map.csv) · [Tracking and scoring](scoring/README.md)

The [registry](protocol/evaluated_methods.json) lists the planners and the number of calls per task. The driver runs all 12 tasks for each planner, once for deterministic methods and 30 times for randomized methods. It runs one trial at a time. Keep the computer free of other heavy workloads during timing tests.

## Quick start on Windows

Extract the complete download to a short, writable folder. Keep the directory structure intact. Use a Windows execution policy that permits reviewed local scripts. The launcher sets RemoteSigned for its own PowerShell process. Organizational execution policies still apply.

Install 64-bit Python 3.12 with venv and pip. For fresh runs install MATLAB, the toolboxes below and a licensed Windows COIN-HSL library that provides MA57. Keep any BLAS, LAPACK and runtime DLLs required by that build in the same folder or point COMMONPARKING_HSL_DEPS at their directories. HSL and MATLAB are distributed separately. No logins, solver output directories, precomputed solutions or absolute paths from the benchmark machine are needed.

1. For a full campaign, double-click **RunCommonParking.cmd**. It discovers installed executables or asks for the missing executable or library. The console displays the output folder. Do not start a second benchmark in parallel.
2. The launcher checks the actual Python version and architecture. If packages are missing it creates a dedicated environment under the current user's local application data and installs the [pinned packages](protocol/requirements.txt) and, if needed, ziglang 0.13.0. The first install needs access to a package index. For offline use install the same wheels in advance and specify the interpreter.
3. Results go to a new sibling folder by default. Select a different location with `-Output`. A full campaign can be paused and resumed with the same output, executables and build. Smoke runs have their own results and never replace the comparison tables.

~~~powershell
.\RunCommonParking.cmd -VerifyOnly
.\RunCommonParking.cmd -CheckOnly -Output ..\parking-build
.\RunCommonParking.cmd -Smoke
.\RunCommonParking.cmd -Replay -Planner TDR_OBCA
.\RunCommonParking.cmd -Replay
.\RunCommonParking.cmd -Resume -Output ..\parking-build
~~~

Choose one command at a time. VerifyOnly checks the manifest, ledger and evidence without third-party packages. Replay uses MATLAB and the geometry modules to reconstruct the references and reapply recorded controls. It does not invoke a planner and requires no HSL library. CheckOnly builds and tests the optimization environment. Smoke makes one invocation per planner and tests the seed schedule. A normal planning failure is a recorded outcome. A missing call or an execution exception fails the check. Resume on a completed CheckOnly directory starts the full campaign. The public GitHub package includes the ZIPs used for Replay. A locally generated checkout without ZIPs keeps the measurements in the run directory instead.

To specify executables, use `-Python` (python.exe), `-MatlabRoot` (the installation directory), `-Hsl` (the MA57 DLL), `-HslDeps` (a semicolon-separated directory list) or `-Zig` (zig.exe). The corresponding environment variables are COMMONPARKING_PYTHON, COMMONPARKING_MATLAB_ROOT, COMMONPARKING_HSL, COMMONPARKING_HSL_DEPS and COMMONPARKING_ZIG. For unattended runs invoke `.\protocol\start.ps1` with the same options. The script does not use interactive file selection unless explicitly requested.

## Windows environment

Use a clean MATLAB path and a writable output directory outside this checkout. The reference environment uses 64-bit Windows, MATLAB R2024a, Python 3.12 and Zig 0.13.0.

| Component | Purpose |
|---|---|
| MATLAB | Planner entry points, case data, geometry, timing and export |
| Optimization Toolbox | Auxiliary speed and path QPs, LP initialization and optional lattice construction |
| Navigation Toolbox | Reeds–Shepp connections |
| Statistics and Machine Learning Toolbox | Nearest-neighbor queries |
| Image Processing Toolbox | Distance transforms |
| Signal Processing Toolbox | Normalized sinc function |
| Parallel Computing Toolbox | HJBA uses a local Processes pool for its branch searches. |
| Zig | C++ MATLAB MEX modules and the C NMPC tracking library |
| CasADi 3.7.2 and IPOPT | Model derivatives and nonlinear programming in a Python worker called by MATLAB |
| HSL MA57 | IPOPT sparse linear solves. Supply a compatible [COIN-HSL library](https://licences.stfc.ac.uk/product/coin-hsl) and its BLAS and LAPACK dependencies. |
| NumPy, SciPy, XlsxWriter and Matplotlib | Simulation data, result checks, workbook and figures |

The [project license](LICENSE) and component notices apply to their respective files. Obtain third-party licensed binaries separately. The [MA57 probe](common/casadi/check_ma57.py) solves a small equality-constrained problem, checks the solver status and verifies the solution.

## Explicit paths for advanced use

From PowerShell in the checkout root, install the packages in a Python 3.12 environment. Set the environment variables above to your local paths first, including the path to Zig. If the HSL library needs several dependency directories, separate them with a semicolon. Omit HslDeps if the dependencies are already available.

~~~powershell
$python = $env:COMMONPARKING_PYTHON
& $python -m pip install -r protocol/requirements.txt
$options = @{
    MatlabRoot = $env:COMMONPARKING_MATLAB_ROOT
    Python = $python
    Zig = $env:COMMONPARKING_ZIG
    Hsl = $env:COMMONPARKING_HSL
    HslDeps = $env:COMMONPARKING_HSL_DEPS
    Output = Join-Path (Split-Path (Get-Location).Path) 'parking-build'
}
.\protocol\run_windows.ps1 @options -CheckOnly
~~~

The [launcher](protocol/run_windows.ps1) builds the libraries in the output directory, checks all MEX paths and the local process profile, probes the NMPC interface and records the build in **build.json**. It checks planner folders, entry points, settings and all 12 physical vehicle definitions. **-CheckOnly** stops before the first planner call. To continue in the same PowerShell session, run

~~~powershell
.\protocol\run_windows.ps1 @options -Resume
~~~

For a full campaign in a fresh empty directory, use the same command without either switch. [RunCampaign](RunCampaign.m) starts with trial 1 of case 3 for each method and fills the remaining keys in a second pass. Every completed key counts once. Randomized calls use the seed `261210000 + 100 × case_id + trial` with indices starting at one. A valid timeout stays in the denominator. An unexpected exception blocks publication.

To pause planning, create an empty file named **pause** inside the **run** directory. The worker finishes the current call and stops between calls. Remove the pause file before resuming. Use **-Resume** only with an unchanged build and campaign. An active worker owns **run/running.lock**. Confirm that the worker has exited before removing any abandoned lock.

| Output path | Contents |
|---|---|
| native | Compiled modules, NMPC library and compiler caches |
| build.json, build.log, planner.log, receipts.log | Build fingerprints and MATLAB diagnostics |
| solver_jobs | Inputs and outputs for individual solver calls |
| run/native | Native MAT result and JSON identity for each registered call |
| run/receipts | Screening decisions, references and digests linking back to the native files |
| run/evaluated | Controller records, contact flags, scores and batch checks |
| publication | Validated trial rows, 12 task tables, overall table and workbook |
| CommonParking | Local checkout with regenerated tables, figures, checksums and verified example replays |

The launcher creates a separate destination when staging a second publication. It leaves the source checkout untouched. Local assembly does not push to a remote.

## Planning and evaluation

Each use of the [common front end](+cp/SearchSeed.m) runs hybrid A* search from the live case. Stage one includes task preparation, search and swept-body verification. Stage two starts at handoff and includes downstream initialization and solving. Each stage has its own 100 s limit, so their summed wall time can exceed 100 s. A single-stage planner has one 100 s limit. The [timing inventory](protocol/timing.json) lists the charged stages for each method.

HJBA starts a local process pool before the planning clock begins. The pool uses up to 12 workers, subject to the capacity of the MATLAB Processes profile. The preflight checks that profile without starting a pool. Each trial recomputes reachability, tests candidate states and samples the connecting states in stage one. Stage two measures elapsed wall time for parallel branch searches. Both stages count toward planning time.

The [MATLAB numerical interface](+cp/RunNlp.m) creates private job inputs. The [worker](common/casadi/worker.py) reads planner models and uses CasADi, IPOPT and MA57. Solver option files are disabled. The [mesh list](scoring/mesh_methods.json) identifies the methods subject to the 400-configuration rule. Planner-specific search and smoothing operations are described in the [implementation guide](protocol/README.md).

Planning time excludes closed-loop simulation. Open-loop admission determines planning success. Only admitted plans proceed to tracking. An execution that makes contact retains its planning outcome and receives no quality score. The [evaluator](scoring/README.md) defines the controller, score terms and averaging rules.

## Run one planner

After the build, keep the same PowerShell session so the process inherits the configured library paths. From the checkout root, this example creates a separate trial directory for case 3 of TriangleArea. Choose an unused example directory.

~~~powershell
$env:CP_EXAMPLE = Join-Path $options.Output 'triangle-example'
& (Join-Path $options.MatlabRoot 'bin\matlab.exe') -wait -singleCompThread -batch "RunAndExport('TriangleArea',3,1,getenv('CP_EXAMPLE'))"
if ($LASTEXITCODE -ne 0) { throw 'MATLAB failed' }
& $options.Python -B scoring/evaluate.py "$env:CP_EXAMPLE\receipts\TriangleArea_03_01.json" --archive "$env:CP_EXAMPLE\replay.mat" --out "$env:CP_EXAMPLE\score.json"
~~~

[RunPlanner](RunPlanner.m) returns a native result in memory. [RunRawPlanner](RunRawPlanner.m) also saves it. [RunAndExport](RunAndExport.m) prepares a scoring receipt. A trajectory must pass screening to produce a tracking replay.

## Verify a completed local campaign

Run these commands from the generated checkout alongside its **run** directory.

~~~powershell
python -B verify_release.py --replay
python -B tests/audit_repeats.py --raw ..\run\native
python -B tests/replay_all.py --assessed ..\run\evaluated\assessed
~~~

The first check uses the packaged examples. The other checks require the local campaign. They compare registered trials with native output, verify archive hashes and replay the recorded commands on the simulated chassis. A fresh NMPC solve requires a new evaluation.

## Replay the recorded trials

The public checkout includes ZIPs under `results/evidence`. Use the first command for an integrity check with Python alone. It verifies the complete trial index, file hashes, seeds, timing records and control streams. For the other steps use an empty output directory, the configured MATLAB session and the Python environment above.

~~~powershell
python -B results/trial_evidence.py --verify --archives results/evidence
python -B results/trial_evidence.py --verify --archives results/evidence --unpack-to ../parking-replay
& (Join-Path $options.MatlabRoot 'bin\matlab.exe') -wait -singleCompThread -batch "addpath('scoring');ExportPublishedReceipts('../parking-replay')"
python -B results/replay_portable.py --work ../parking-replay
~~~

For one planner, add `--planner TriangleArea` to the unpack and replay commands and call `ExportPublishedReceipts('../parking-replay','TriangleArea')` in MATLAB. Set `COMMONPARKING_PYTHON` to the same Python executable before starting MATLAB if it is not on PATH. The launcher sets this variable automatically.

The public exporter verifies the exact selected trial set against the release manifest, checking each planner's measurement group, source hashes, seed, native metadata and public MAT bytes. It starts with a new receipt directory. `ExportBatch` is for fresh runs and resumes within one campaign only. MATLAB recreates the reference for each admitted plan. The last command checks the native outcomes and stage times, then applies the recorded controls on the simulator, counts contacts, and compares the stops, terminal errors and score components. The simulator never calls a planner during this check. On a new machine, floating-point differences can affect equality tests.

## Share a new run

A locally generated checkout keeps its measurements outside the source tree. Use the stage directory printed by the batch command. A resumed run may have a suffixed directory name. Use that exact path for both commands below.

The [MATLAB exporter](protocol/PreparePortableTrials.m) writes separate copies for records containing machine-specific fields. It replaces working directories and the solver library path with a dot. For TDR-OBCA, it copies the public properties of the speed QP options object to a plain structure and checks their values. The planner still uses quadprog. The packer compares the exported arrays and status fields against the measurements, then binds the archives to this run's ledger.

~~~powershell
$base = $options.Output
$stage = Join-Path $base 'publication'
$run = Join-Path $base 'run'
$clean = Join-Path $base 'portable'
$archives = Join-Path $base 'evidence'
$env:CP_LOCAL_NATIVE = Join-Path $run 'native'
$env:CP_PORTABLE = $clean
& (Join-Path $options.MatlabRoot 'bin\matlab.exe') -wait -singleCompThread -batch "addpath('protocol'); PreparePortableTrials(getenv('CP_LOCAL_NATIVE'),getenv('CP_PORTABLE'))"
if ($LASTEXITCODE) { throw 'MATLAB export failed' }
& $options.Python -B results/trial_evidence.py --create --native $env:CP_LOCAL_NATIVE --assessed (Join-Path $run 'evaluated\assessed') --portable-native $clean --archives $archives --trials (Join-Path $stage 'results\trials400.json')
if ($LASTEXITCODE) { throw 'Evidence verification failed' }
& $options.Python -B results/assemble_release.py --stage $stage --dest (Join-Path $base 'Shareable') --evidence $archives
~~~

Choose unused directories for the portable copies, archives and shareable checkout. To verify the new package, run the replay commands from the Shareable directory.

## Solver roles

MATLAB launches the registered planners. The nonlinear programming worker uses CasADi through its Python interface, with IPOPT and MA57. Install the HSL library separately. The worker does not substitute a different linear solver when MA57 is unavailable.

GearQP and TDR-OBCA use MATLAB `quadprog` for auxiliary speed calculations. ReducedSeed also uses `linprog`. TEB updates the band with a Levenberg–Marquardt solver. PrAC uses a task-independent motion primitive library. The common nonlinear solver does not replace method-specific recursions, conjugate-gradient refinements or shooting algorithms. See the [method settings and timing boundaries](protocol/README.md).
