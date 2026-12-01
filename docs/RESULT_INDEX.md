# Recorded outcomes

The release contains 26 implementations and 312 recorded calls on 12 fixed terminal-parking cases. Each count below has denominator 12. These archived measurements were retained unchanged when the release was aligned with the survey's final reference set.

Planner success, successful evaluation, terminal attainment, and zero measured collision frames are distinct outcomes. Runtime medians include every attempted planner call, including failures; execution duration and smoothness medians include successful evaluations only. They are descriptive records, not controlled cross-method rankings. Each implementation provides one stored run per case.

| Implementation / source | Native | Evaluated | Terminal | Zero collision | Joint | Planner s | Execution s | Smoothness |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| [BL_Dijkstra](../planners/BL_Dijkstra/README.md) | 12 | 12 | 0 | 9 | 0 | 41.48 | 45.33 | 194.26 |
| [BOMP](../planners/BOMP/README.md) | 2 | 2 | 0 | 0 | 0 | 31.80 | 52.49 | 226.37 |
| [BiRRT_HC](../planners/BiRRT_HC/README.md) | 11 | 11 | 5 | 11 | 5 | 7.24 | 50.45 | 212.33 |
| [CC_PRM](../planners/CC_PRM/README.md) | 7 | 7 | 7 | 7 | 7 | 12.64 | 27.58 | 323.02 |
| [CPRM](../planners/CPRM/README.md) | 7 | 7 | 4 | 7 | 4 | 3.89 | 58.95 | 194.74 |
| [DFTPAV_Path](../planners/DFTPAV_Path/README.md) | 11 | 11 | 8 | 8 | 7 | 14.13 | 23.46 | 93.57 |
| [DL_IAPS_PJSO](../planners/DL_IAPS_PJSO/README.md) | 12 | 12 | 12 | 12 | 12 | 3.79 | 33.49 | 86.45 |
| [HA_CG](../planners/HA_CG/README.md) | 12 | 12 | 7 | 12 | 7 | 3.44 | 29.68 | 131.13 |
| [HJBA](../planners/HJBA/README.md) | 12 | 12 | 5 | 10 | 4 | 84.05 | 32.16 | 161.86 |
| [H_OBCA](../planners/H_OBCA/README.md) | 12 | 12 | 12 | 5 | 5 | 1.64 | 12.07 | 91.06 |
| [IndirectOCP](../planners/IndirectOCP/README.md) | 7 | 7 | 7 | 7 | 7 | 76.20 | 24.58 | 86.30 |
| [LIOM](../planners/LIOM/README.md) | 8 | 8 | 8 | 8 | 8 | 3.85 | 12.95 | 143.22 |
| [LamirauxSmooth](../planners/LamirauxSmooth/README.md) | 12 | 11 | 11 | 9 | 9 | 62.74 | 24.58 | 104.86 |
| [LatticeOCP](../planners/LatticeOCP/README.md) | 2 | 2 | 2 | 2 | 2 | 1.47 | 15.23 | 159.44 |
| [LaumondRS](../planners/LaumondRS/README.md) | 12 | 12 | 4 | 4 | 1 | 2.96 | 31.13 | 178.00 |
| [OSEHS](../planners/OSEHS/README.md) | 10 | 10 | 6 | 9 | 5 | 12.76 | 36.85 | 176.05 |
| [PointPotentialOCP](../planners/PointPotentialOCP/README.md) | 3 | 3 | 3 | 3 | 3 | 27.15 | 9.22 | 144.01 |
| [RITP](../planners/RITP/README.md) | 10 | 10 | 10 | 10 | 10 | 0.55 | 40.06 | 108.96 |
| [SE2_NMPC](../planners/SE2_NMPC/README.md) | 11 | 11 | 11 | 11 | 11 | 6.58 | 10.60 | 171.19 |
| [Sinusoid_RTR](../planners/Sinusoid_RTR/README.md) | 12 | 12 | 12 | 11 | 11 | 11.71 | 131.34 | 407.83 |
| [TDR_OBCA](../planners/TDR_OBCA/README.md) | 12 | 12 | 12 | 5 | 5 | 2.51 | 17.05 | 142.11 |
| [TEB](../planners/TEB/README.md) | 12 | 12 | 11 | 8 | 7 | 2.52 | 15.52 | 86.00 |
| [TPCKC](../planners/TPCKC/README.md) | 5 | 5 | 5 | 5 | 5 | 14.59 | 9.77 | 122.68 |
| [TriangleArea](../planners/TriangleArea/README.md) | 11 | 11 | 9 | 4 | 2 | 11.20 | 11.80 | 150.58 |
| [VPF](../planners/VPF/README.md) | 3 | 3 | 2 | 3 | 2 | 121.02 | 19.29 | 91.30 |
| [WGRRT](../planners/WGRRT/README.md) | 11 | 11 | 6 | 5 | 2 | 7.62 | 32.49 | 178.06 |

Joint means terminal tolerance and zero measured collision frames on the same execution. The evaluator is an ideal-model whole-horizon tracking surrogate; measured noncollision does not prove continuous-time or physical safety. See [evaluation](../evaluation/README.md), [environment](ENVIRONMENT.json), and each method's documented adaptations.

## Terminal-tolerance sensitivity

The following reclassifies saved endpoint errors; no planner or evaluator is rerun. Missing saved errors remain unassessed.

| Position tolerance per axis | Heading | Endpoint errors available | Terminal | Terminal and zero collision |
|---|---:|---:|---:|---:|
| 0.005 m | 0.5 degrees | 238 | 132 | 107 |
| 0.01 m | 1 degrees | 238 | 179 | 141 |
| 0.02 m | 2 degrees | 238 | 206 | 163 |
| 0.05 m | 5 degrees | 238 | 232 | 181 |

Run `addpath('tests'); AuditPublishedResults` to load and verify every retained MAT/JSON result. Each method's `results/<name>/metrics.json` contains complete per-case outcomes. The JSON summary and the manuscript use the same retained records.
