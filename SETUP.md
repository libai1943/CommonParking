# CommonParking planner setup

This directory contains 73 planner entry points and 12 static scenes. Run these commands from the directory containing `SetupCommonParking.m`. Start a fresh MATLAB session to avoid name collisions with other installations. For one planner, install only its dependencies. The full setup below covers the complete registry.

## Runtime and licenses

The tested host uses 64-bit Windows, MATLAB R2024a and Python 3.12. The external solver launcher uses Windows .NET process management. Copying a Windows build to another platform will require a replacement process launcher and native builds for that platform.

| Component | Use | Setup |
|---|---|---|
| MATLAB | Common interface, geometry and solvers | Supply a licensed installation. Optimization Toolbox provides `fmincon`, `fminunc` and `quadprog`. Navigation Toolbox supplies `reedsSheppConnection`. HJBA uses Parallel Computing Toolbox and a local Processes pool with up to eight workers. |
| C++ MEX | Steering connectors and discrete kernels | Use a compiler configured with `mex -setup C++`, or supply a Windows Zig 0.13 executable. The PointPotentialOCP build below also uses Zig. |
| AMPL and IPOPT | AMPL models for constrained trajectory optimization | Provide a licensed AMPL installation supporting the problem sizes and an IPOPT solver with the requested HSL MA57 and MA97 linear solvers. Obtain HSL under the terms applicable to your use. Put `ampl.exe`, `ipopt.exe` and the required runtime libraries in the installation directory. |
| IPOPT C API | PointPotentialOCP | Use the Windows CasADi package containing the IPOPT headers, import library and DLLs. This method has a separate native build. |
| HOPE | Inference on CPU | Supply the authors' source and weights, verified as described below. |
| C compiler | Fresh closed-loop tracking | Install GCC, Clang or Zig with its C compiler driver. The saved NMPC commands can be replayed with NumPy and SciPy alone. |

The [project license](LICENSE) is GPL version 3. Retain the component licenses, notices and third-party attributions in the planner directories. MATLAB, AMPL, HSL, the external HOPE files, compiler installations and compiled binaries must be provided separately.

## Configure and build

### Feedback controller

From the repository root, install the Python dependencies. Use the first replay to verify saved control commands. Compile the [single-shooting controller](scoring/segment_nmpc.c) before evaluating fresh plans or recomputing the feedback commands.

~~~sh
python -m pip install -r scoring/requirements.txt
python verify_release.py --replay
python scoring/build_nmpc.py
python scoring/evaluate.py results/examples/HA_CG_01_01.mat --retrack
~~~

The [Python interface](scoring/fast_mpc.py) loads the shared library from the scoring directory by default. To use a build in another location, set `COMMONPARKING_NMPC_LIB` to its absolute file path. Build from the bundled C source for the target system.

A fresh tracking run uses the [two-stage controller](protocol/README.md#how-a-submitted-motion-is-executed) for each forward or reverse run. The controller groups 2,000 prediction steps into 20 control blocks. It updates every 0.1 s on approach and executes the final stopping sequence in full, using the duration chosen by the terminal solve. The next run starts from the actual stopped state. Rebuild the library after changing the solver source and recompute the commands with `--retrack`.

### MATLAB planners

Set the symbols below in MATLAB using absolute paths on the host. A fresh directory for `COMMONPARKING_WORK` keeps solver scratch files and native logs separate from published data. The work directory must be writable.

~~~matlab
root = SetupCommonParking();
setenv('COMMONPARKING_WORK', fullfile(tempdir,'commonparking-jobs'));
setenv('COMMONPARKING_AMPL_DIR', amplDirectory);
setenv('OMP_NUM_THREADS','1');
setenv('OPENBLAS_NUM_THREADS','1');
setenv('MKL_NUM_THREADS','1');
BuildNativeModules();       % or BuildNativeModules(zigExecutable)
~~~

The builder compiles fourteen modules used by BIAGT, BicchiTangents, BL_Dijkstra, CC_PRM, DPGrid, GraphBellman, BiRRT_HC, BiRRT_HCR, HJBA, GuoStrategy, GHATarget, DirectMap, WadaPPR and SobolJoint. Other planners can call these kernels through shared functions. The five modules from GuoStrategy through SobolJoint are built in their planner directories. SobolJoint uses the steering sources shipped with BIAGT and the HC connector. PrAC ships with its task-independent lattice. Run `BuildPrAC()` to regenerate the lattice with the published defaults. For the other nine modules, the default destination is under `tempdir/CommonParking/<module>/<architecture>`. Rebuild after a MATLAB or platform change. Individual `Build*.m` files document environment overrides for custom cache locations.

Every reference export runs the HC and HCR clock checks. Build both steering modules with `BuildHCSteer` and `BuildHCRSteer` even for a single planner if you need a scoring receipt. GuoStrategy also uses the CC connector. The full build above includes all three.

### ArtRef and solver scratch space

Use a Python interpreter with NumPy, SciPy and CasADi from [the scoring requirements](scoring/requirements.txt). Set `COMMONPARKING_ARTREF_PYTHON` to its absolute executable path before calling ArtRef. Set `COMMONPARKING_WORK` to a new writable directory for each batch, including reruns of the same tasks. Solver files and the Python interface use that directory. The interchange files include the case number.

### PointPotentialOCP

In PowerShell set `$zig` to the Zig executable, `$matlabRoot` to the MATLAB installation and `$casadi` to the directory containing `include/coin-or`, `libipopt.dll.a` and `libipopt-3.dll`. For a Python CasADi installation, locate that directory with `python -c "import casadi,pathlib; print(pathlib.Path(casadi.__file__).parent)"`. Use the same two directories when starting MATLAB or set the corresponding variables inside MATLAB.

~~~powershell
$point = Join-Path $env:TEMP 'CommonParking/point-potential/win64'
& ./planners/PointPotentialOCP/build_full.ps1 -Zig $zig -Casadi $casadi -MATLAB $matlabRoot -OutputDirectory $point
$env:COMMONPARKING_POINT_DIR = $point
$env:COMMONPARKING_IPOPT_LIBDIR = $casadi
~~~

Build both `full_ipopt.exe` and `point_full_mex.mexw64` from the supplied [solver source](planners/PointPotentialOCP/full_ipopt.c). This solver fixes the departure wheel angle and lets the wheels finish at any admissible angle. The optional interval derivative generator `build_interval.py` requires Python CasADi. Its output is already included.

### HOPE

Obtain the [authors' repository](https://github.com/jiamiya/HOPE) including the files in `src/model/ckpt`. The source directory must contain `configs.py`, `env` and `model`. Use a separate Python 3.12 environment. Install the tested packages and verify the external files before loading weights.

~~~powershell
python -m pip install -r ./planners/HOPE/requirements.txt
python ./planners/HOPE/CheckSource.py $hopeSource
$env:COMMONPARKING_HOPE_SOURCE = $hopeSource
$env:COMMONPARKING_PYTHON = (Get-Command python).Source
~~~

The [manifest](planners/HOPE/checkpoint.json) identifies the external release by SHA-256 for 22 source files with normalized line endings and the two binary files `HOPE_SAC1.pt` and `autoencoder.pt`. The runner checks the SAC1 digest before loading. A changed upstream file requires a matching checkout. Policy initialization precedes online timing.

## Reusable task inputs

The physical model is loaded by `LoadCase`. The planning model has a 1 cm envelope at the front, rear and both sides. The measurements for reusable task-specific inputs are charged to each consuming call.

- `data/shared_seeds_1cm/f080` contains 12 shared hybrid A* search initializations and their swept-body checks. The steering-curvature fraction used for these seeds is 0.8. The consuming planner checks the case and geometry before reuse. To regenerate in a separate directory, set `COMMONPARKING_SEED_OUTPUT` and run `PrepareSafeSeeds(0.8)`. Set `COMMONPARKING_SHARED_SEEDS` to that parent directory for use.
- `data/hjba_guidance_1cm` contains 12 HJBA candidate-pose sets. `PrepareHJBAOffline(folder)` rebuilds them using the HJBA kernel. Set `COMMONPARKING_HJBA_GUIDANCE` to select this directory.
- NeuralFieldParking constructs the topology in the timed solver. Optional topology checks use separate local files. Run the following in MATLAB. Set `COMMONPARKING_NEURAL_CACHE` first to choose a writable directory outside the source tree. With no override, the default is `data/neural_field_1cm`.

~~~matlab
PrepareNeuralTopology();
CheckNeuralTopology();
CheckPlannerSetup();
~~~

The preparation routines skip existing files. For an independent regeneration choose an empty destination. `CheckNeuralTopology` checks the vehicle and per-scene counts against [the reference inventory](protocol/neural_topology.json). To regenerate and compare every topology field, run `CheckNeuralTopology([],true)` for the default folder or `CheckNeuralTopology(getenv('COMMONPARKING_NEURAL_CACHE'),true)` for a custom folder. `CheckPlannerSetup` verifies registry consistency, scene identities and dependency presence. Installed licenses and numerical convergence require a real run.

## Run and inspect the raw records

~~~matlab
root = SetupCommonParking();
out = tempname();
[result, record] = RunRawPlanner('HA_CG',1,1,out);
disp(result.status)
disp(record.planning_wall_s)
~~~

Each planner also provides `Run_<name>(caseId,trial,outputDir)`. The first two arguments are one-based. The runner uses a single MATLAB computational thread, seed `261210000 + 100*caseId + trial`, and the repeat count in [the registry](protocol/evaluated_methods.json). Leave `COMMONPARKING_TUNING` unset for the [published settings](protocol/selected_settings.json). The solver stage has a 100 s budget. Planning time also includes the measured generation time for any reused hybrid A* search input with its swept-body check or the HJBA task guidance. The [timing protocol](README.md#timing-and-repeatability) reports closed-loop execution separately. Some native solvers stop earlier under method-specific limits.

The example creates `HA_CG_01_01.mat` with the native `result` structure and a matching JSON record. The MAT preserves the returned path or trajectory and available solver and diagnostic fields. JSON records status, output presence, seed and timing. A candidate may be present even if a native check fails. Preserve both fields for the separate scoring step. Existing records are protected from overwrite. Omit the output directory for an in-memory call.

For a batch, supply a JSON array with `planner` and `trials` as in the registry. Optional `case_ids` and `trial_ids` select subsets. Run `RunReconditioned(planPath,out,'plan')`. Completed MAT/JSON pairs are skipped. A partial pair must be inspected or moved before retrying. Use separate output directories for different builds or configurations.

