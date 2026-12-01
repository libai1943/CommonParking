# CommonParking

A MATLAB benchmark for motion planning in 12 static terminal-parking scenes. Frozen geometry, start/goal poses, vehicle limits, and independent execution assessment support reusable comparisons.

[Scene descriptors](docs/SCENE_DESCRIPTORS.md) · [Recorded outcomes](docs/RESULT_INDEX.md) · [Evaluation protocol](evaluation/README.md) · [Result contract](docs/RESULT_FORMAT.md) · [Method families](docs/METHOD_CATEGORIES.md)

## Run a planner

```matlab
SetupCommonParking;
caseData = LoadCase(1);
result = RunPlanner('HA_CG',1);
evaluation = EvaluateResult(result,caseData);
PlotEvaluation(result,evaluation,caseData);
```

`RunPlanner` takes exactly a planner name and case ID. It neither writes result files nor opens plots. Settings are in each planner's `Config.m`. Public results are paths or time-stamped trajectories. Paths receive per-gear speed profiles before the common evaluator reconstructs executable motion. Native success and measured terminal/collision outcomes are reported separately.

MATLAB R2024a was used. Several planners require Navigation Toolbox or Optimization Toolbox; each source README lists its exact dependencies. Numerical planners and the evaluator can require a separately licensed AMPL/Ipopt runtime configured with `setpref('CommonParking','AmplDirectory','path/to/runtime')`. Runtime executables and licenses are not distributed. Native geometry modules are compiled using the documented `Build...` functions; compiled binaries and solver scratch files stay outside the source tree.

The common vehicle uses a 2.8 m wheelbase, 1.942 m body width, 0.96/0.929 m front/rear overhangs, and bounds of 2.5 m/s speed, 1 m/s² acceleration, 0.7 rad steering, and 0.5 rad/s steering rate. Full specifications are in `BenchmarkConfig.m`.

## Available implementations

The release implements 27 methods associated with the survey's final methodological reference set. The implementation documents distinguish paper mechanisms, selected components, numerical substitutions, initialization adapters, and common-vehicle changes. They are independent implementations, not author-certified reproductions.

| Name | Method documentation | Recorded cases |
|---|---|---|
| BL_Dijkstra | [Source and settings](planners/BL_Dijkstra/README.md) | [12-case metrics](results/BL_Dijkstra/metrics.json) |
| BOMP | [Source and settings](planners/BOMP/README.md) | [12-case metrics](results/BOMP/metrics.json) |
| BiRRT_HC | [Source and settings](planners/BiRRT_HC/README.md) | [12-case metrics](results/BiRRT_HC/metrics.json) |
| CC_PRM | [Source and settings](planners/CC_PRM/README.md) | [12-case metrics](results/CC_PRM/metrics.json) |
| CPRM | [Source and settings](planners/CPRM/README.md) | [12-case metrics](results/CPRM/metrics.json) |
| DFTPAV_Path | [Source and settings](planners/DFTPAV_Path/README.md) | [12-case metrics](results/DFTPAV_Path/metrics.json) |
| DL_IAPS_PJSO | [Source and settings](planners/DL_IAPS_PJSO/README.md) | [12-case metrics](results/DL_IAPS_PJSO/metrics.json) |
| HA_CG | [Source and settings](planners/HA_CG/README.md) | [12-case metrics](results/HA_CG/metrics.json) |
| HJBA | [Source and settings](planners/HJBA/README.md) | [12-case metrics](results/HJBA/metrics.json) |
| H_OBCA | [Source and settings](planners/H_OBCA/README.md) | [12-case metrics](results/H_OBCA/metrics.json) |
| IndirectOCP | [Source and settings](planners/IndirectOCP/README.md) | [12-case metrics](results/IndirectOCP/metrics.json) |
| LIOM | [Source and settings](planners/LIOM/README.md) | [12-case metrics](results/LIOM/metrics.json) |
| LamirauxSmooth | [Source and settings](planners/LamirauxSmooth/README.md) | [12-case metrics](results/LamirauxSmooth/metrics.json) |
| LatticeOCP | [Source and settings](planners/LatticeOCP/README.md) | [12-case metrics](results/LatticeOCP/metrics.json) |
| LaumondRS | [Source and settings](planners/LaumondRS/README.md) | [12-case metrics](results/LaumondRS/metrics.json) |
| OSEHS | [Source and settings](planners/OSEHS/README.md) | [12-case metrics](results/OSEHS/metrics.json) |
| PointPotentialOCP | [Source and settings](planners/PointPotentialOCP/README.md) | [12-case metrics](results/PointPotentialOCP/metrics.json) |
| RITP | [Source and settings](planners/RITP/README.md) | [12-case metrics](results/RITP/metrics.json) |
| SE2_NMPC | [Source and settings](planners/SE2_NMPC/README.md) | [12-case metrics](results/SE2_NMPC/metrics.json) |
| Sinusoid_RTR | [Source and settings](planners/Sinusoid_RTR/README.md) | [12-case metrics](results/Sinusoid_RTR/metrics.json) |
| TDR_OBCA | [Source and settings](planners/TDR_OBCA/README.md) | [12-case metrics](results/TDR_OBCA/metrics.json) |
| TEB | [Source and settings](planners/TEB/README.md) | [12-case metrics](results/TEB/metrics.json) |
| TPCKC | [Source and settings](planners/TPCKC/README.md) | [12-case metrics](results/TPCKC/metrics.json) |
| TriangleArea | [Source and settings](planners/TriangleArea/README.md) | [12-case metrics](results/TriangleArea/metrics.json) |
| VPF | [Source and settings](planners/VPF/README.md) | [12-case metrics](results/VPF/metrics.json) |
| WGRRT | [Source and settings](planners/WGRRT/README.md) | [12-case metrics](results/WGRRT/metrics.json) |

| FeedbackParking | [Source and settings](planners/FeedbackParking/README.md) | [12-case metrics](results/FeedbackParking/metrics.json) |

## Load and verify results

```matlab
[result,metrics,status] = LoadPublishedResult('HA_CG',1);
addpath('tests');
AuditPublishedResults;
```

There are 324 stored calls, including a new, separately documented 12-case FeedbackParking run. The loader handles ordinary MAT files and lossless chunked artifacts with byte-count/SHA-256 verification. The original 26 implementations' recorded trajectories, samples, statuses and metrics remain unchanged. Detailed outcomes, failure codes, tolerance sensitivity and metric definitions are linked above. Runtime includes initialization and planning but excludes evaluation and one-time compilation. One run per task and differing implementation budgets preclude statistical success-rate or controlled latency claims.

The sinusoidal steering method uses a separately documented geometric-search adapter. Its required geometric helpers are stored locally within that implementation; their attribution remains intact.

## Evaluation scope

The evaluation uses ideal bicycle-model tracking, independent numerical integration, rectangular-body collision checks at 1 ms, and a 1 cm-per-axis/1 degree terminal tolerance. Zero measured collision frames is a sampled result. Sensor uncertainty, tire dynamics, dynamic-agent interaction and embedded timing require additional experiments. The benchmark reports duration and the components of its conventional smoothness index separately.

The benchmark and evidence tables can be extended with additional cases, algorithms and execution models while retaining explicit protocol versions. See `LICENSE` and per-directory third-party notices.

## Additional mechanism and reconstruction evidence

[GuidanceRules](planners/GuidanceRules/README.md) is a domain-restricted knowledge-based mechanism example, with native tests but no common 12-case evaluation coverage. The [fuzzy-parking audit](planners/FuzzyParking/README.md) records recoverable rules and missing numerical specifications; it is not an executable benchmark planner. FeedbackParking extends the evaluated set to four families, with all eight geometry-domain rejections and all unsuccessful execution outcomes retained.
