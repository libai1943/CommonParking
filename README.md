# CommonParking

CommonParking provides twelve terminal-parking cases, 33 implemented motion generators, a common vehicle model and an execution evaluator. The current comparison uses a **5000 ms online planning budget**. It compares success and motion quality within that budget.

## Current methods

| Planner | Population | Runs per case | Joint success (%) |
|---|---|---:|---:|
| [BL_Dijkstra](planners/BL_Dijkstra) | Reviewed method | 1 | 0.0 |
| [BOMP](planners/BOMP) | Reviewed method | 1 | 0.0 |
| [BiRRT_HC](planners/BiRRT_HC) | Reviewed method | 30 | 51.1 |
| [CC_PRM](planners/CC_PRM) | Reviewed method | 30 | 57.5 |
| [CPRM](planners/CPRM) | Reviewed method | 30 | 28.6 |
| [DFTPAV_Path](planners/DFTPAV_Path) | Reviewed method | 1 | 50.0 |
| [DL_IAPS_PJSO](planners/DL_IAPS_PJSO) | Reviewed method | 1 | 25.0 |
| [FeedbackParking](planners/FeedbackParking) | Reviewed method | 1 | 0.0 |
| [GuidanceRules](planners/GuidanceRules) | Reviewed method | 1 | 0.0 |
| [HA_CG](planners/HA_CG) | Reviewed method | 1 | 33.3 |
| [HJBA](planners/HJBA) | Reviewed method | 30 | 64.4 |
| [HOPE](planners/HOPE) | Reviewed method | 30 | 37.8 |
| [H_OBCA](planners/H_OBCA) | Reviewed method | 1 | 33.3 |
| [IndirectOCP](planners/IndirectOCP) | Reviewed method | 1 | 0.0 |
| [LIOM](planners/LIOM) | Reviewed method | 1 | 25.0 |
| [LamirauxSmooth](planners/LamirauxSmooth) | Reviewed method | 30 | 55.6 |
| [LatticeOCP](planners/LatticeOCP) | Reviewed method | 1 | 0.0 |
| [LaumondRS](planners/LaumondRS) | Reviewed method | 30 | 11.4 |
| [NeuralFieldParking](planners/NeuralFieldParking) | Reviewed method | 1 | 0.0 |
| [OSEHS](planners/OSEHS) | Reviewed method | 1 | 8.3 |
| [PointPotentialOCP](planners/PointPotentialOCP) | Reviewed method | 1 | 0.0 |
| [RITP](planners/RITP) | Reviewed method | 1 | 0.0 |
| [RRTStarConnect](planners/RRTStarConnect) | Reviewed method | 30 | 56.1 |
| [ReedsSheppBaseline](planners/ReedsSheppBaseline) | Reviewed method | 1 | 8.3 |
| [SE2_NMPC](planners/SE2_NMPC) | Reviewed method | 1 | 50.0 |
| [Sinusoid_RTR](planners/Sinusoid_RTR) | Reviewed method | 30 | 84.7 |
| [TDR_OBCA](planners/TDR_OBCA) | Reviewed method | 1 | 41.7 |
| [TEB](planners/TEB) | Reviewed method | 30 | 58.6 |
| [TPCKC](planners/TPCKC) | Reviewed method | 1 | 25.0 |
| [TriangleArea](planners/TriangleArea) | Reviewed method | 1 | 16.7 |
| [VPF](planners/VPF) | Reviewed method | 1 | 0.0 |
| [WGRRT](planners/WGRRT) | Reviewed method | 30 | 11.1 |
| [DPGrid](planners/DPGrid) | Additional control | 1 | 83.3 |

Reviewed methods correspond to the final survey bibliography. Additional controls satisfy at least 10/12 joint successes under the prescribed complete-run assessment. Conclusions about the reviewed mechanisms use the reviewed-method population; the additional controls provide reusable reference implementations.

## Run a case

Open this directory in MATLAB R2024a and run `RunMe.m`. Select a planner and case. `RunPlanner` generates a path or trajectory and `EvaluateResult` performs shared execution assessment. The HOPE directory supplies its CPU PyTorch policy entry point and the MATLAB importer.

The common vehicle uses a 2.8 m wheelbase, 1.942 m width, signed speed bounded by 2.5 m/s, acceleration by 1 m/s², steering by 0.7 rad and steering rate by 0.5 rad/s. Terminal attainment requires each position-axis error at most 1 cm and wrapped heading error at most 1 degree. Full-body contact is checked at 1 ms execution frames, including the endpoint. Joint success requires both conditions on the same execution and a planning output within the budget.

Convergent methods stop normally on convergence. Continuing methods retain a native admissible incumbent and improve it while the shared deadline permits. A call returning after 5000 ms is unsuccessful. Compiler/model/pool preparation, shared initialization, native offline libraries and reachable/network guidance are prepared outside online timing. Execution assessment follows planning under its own solver resources.

## Shared inputs and configuration

The `cases` folder contains the immutable polygons and endpoint tasks. `data` contains the common Hybrid A* initial paths and longitudinal timing, HJ reachable guidance, neural-network topology and the comparison plan. A generic initializer is supplied where the method needs one; the defining search, steering, rule, lattice or policy mechanisms remain in place. Low-level numerical settings are visible in each module and the common deadline handler.

MATLAB Navigation Toolbox and Optimization Toolbox are used by the relevant modules. HJBA uses a process pool prepared before online timing. Native geometric modules are built from the included C++ source using the module's `Build...` function and a configured MATLAB compiler, or the documented optional Zig argument. AMPL/Ipopt is configured with `setpref('CommonParking','AmplDirectory','path/to/runtime')`; solver executables and licenses are supplied by the user. HOPE uses the authors' pretrained CPU PyTorch model. Source and third-party license notices accompany the included components.

Run `BuildNativeModules` once after configuring `mex -setup C++`, then `WarmupFiveSecond('data/benchmark_plan.json')` before measuring a batch. `RunTests` exercises the equation/geometry and budget contracts. The complete comparison can be run with `RunFiveSecondTrials('data/benchmark_plan.json','my-results','plan')`, followed by the separate HOPE entry/import and `RunFiveSecondTrials('data/benchmark_plan.json','my-results','evaluate')`. Runtime compilers, solver executables, checkpoints and temporary files remain outside this source distribution.

## Results and evidence

- [Protocol](docs/protocol.json) and [environment](docs/environment.json).
- [Algorithm contracts](docs/algorithm_contracts.csv) link each implementation to its mechanism and publication identity.
- [All prescribed outcomes](docs/trial_outcomes.csv), [case results](docs/case_outcomes.csv) and [quality distributions](docs/trial_summary.json).
- [Within-case quality statistics](docs/case_quality.json) report means, medians, extrema and sample variances across the prescribed repetitions, conditional on joint passes.
- [Equation and geometry checks](docs/equation_geometry_tests.json).

The `results` folder supplies each method's first prescribed call for every case, including failures. Use `LoadPublishedResult(planner,caseId)` to inspect a saved output; use `RunPlanner` to generate a fresh one. The complete repeated-call outcomes and seeds are in `docs`. `python scripts/verify_release.py` checks the current source, result files and complete-run statistics.

Deterministic planners have one call per case. Stochastic planners have thirty seeded calls per case. Quality distributions condition on joint passes; unsuccessful calls stay in the success denominator. Runtime is retained in the raw records for the deadline check. The manuscript compares solution quality and success under the fixed budget. These results concern the frozen cases, common vehicle, implemented generators and stated protocol.
