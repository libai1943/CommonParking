# Recorded outcomes

27 implementations, 324 calls, 12 frozen terminal-parking cases. The original 26 implementations retain their saved results unchanged. FeedbackParking adds a separate 12-case run on 2 December 2026 (local date), with its own environment record.

Native success, successful numerical evaluation, terminal attainment, and zero measured collision frames are separate outcomes. No pooled class success probability or controlled runtime ranking is inferred.

| Implementation / source | Native | Evaluated | Terminal | Zero collision | Joint | Planner s | Execution s | Smoothness |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| [BL_Dijkstra](../planners/BL_Dijkstra/README.md) | 12 | 12 | 0 | 9 | 0 | 41.478 | 45.333 | 194.256 |
| [BOMP](../planners/BOMP/README.md) | 2 | 2 | 0 | 0 | 0 | 31.796 | 52.494 | 226.372 |
| [BiRRT_HC](../planners/BiRRT_HC/README.md) | 11 | 11 | 5 | 11 | 5 | 7.243 | 50.450 | 212.326 |
| [CC_PRM](../planners/CC_PRM/README.md) | 7 | 7 | 7 | 7 | 7 | 12.639 | 27.581 | 323.022 |
| [CPRM](../planners/CPRM/README.md) | 7 | 7 | 4 | 7 | 4 | 3.890 | 58.947 | 194.738 |
| [DFTPAV_Path](../planners/DFTPAV_Path/README.md) | 11 | 11 | 8 | 8 | 7 | 14.131 | 23.461 | 93.572 |
| [DL_IAPS_PJSO](../planners/DL_IAPS_PJSO/README.md) | 12 | 12 | 12 | 12 | 12 | 3.788 | 33.486 | 86.450 |
| [FeedbackParking](../planners/FeedbackParking/README.md) | 4 | 4 | 0 | 2 | 0 | 0.020 | 73.561 | 167.467 |
| [HA_CG](../planners/HA_CG/README.md) | 12 | 12 | 7 | 12 | 7 | 3.438 | 29.683 | 131.127 |
| [HJBA](../planners/HJBA/README.md) | 12 | 12 | 5 | 10 | 4 | 84.050 | 32.162 | 161.855 |
| [H_OBCA](../planners/H_OBCA/README.md) | 12 | 12 | 12 | 5 | 5 | 1.635 | 12.072 | 91.062 |
| [IndirectOCP](../planners/IndirectOCP/README.md) | 7 | 7 | 7 | 7 | 7 | 76.200 | 24.575 | 86.300 |
| [LIOM](../planners/LIOM/README.md) | 8 | 8 | 8 | 8 | 8 | 3.849 | 12.945 | 143.215 |
| [LamirauxSmooth](../planners/LamirauxSmooth/README.md) | 12 | 11 | 11 | 9 | 9 | 62.736 | 24.584 | 104.855 |
| [LatticeOCP](../planners/LatticeOCP/README.md) | 2 | 2 | 2 | 2 | 2 | 1.469 | 15.234 | 159.435 |
| [LaumondRS](../planners/LaumondRS/README.md) | 12 | 12 | 4 | 4 | 1 | 2.964 | 31.129 | 177.998 |
| [OSEHS](../planners/OSEHS/README.md) | 10 | 10 | 6 | 9 | 5 | 12.759 | 36.853 | 176.047 |
| [PointPotentialOCP](../planners/PointPotentialOCP/README.md) | 3 | 3 | 3 | 3 | 3 | 27.151 | 9.220 | 144.007 |
| [RITP](../planners/RITP/README.md) | 10 | 10 | 10 | 10 | 10 | 0.549 | 40.059 | 108.964 |
| [SE2_NMPC](../planners/SE2_NMPC/README.md) | 11 | 11 | 11 | 11 | 11 | 6.582 | 10.602 | 171.191 |
| [Sinusoid_RTR](../planners/Sinusoid_RTR/README.md) | 12 | 12 | 12 | 11 | 11 | 11.706 | 131.342 | 407.828 |
| [TDR_OBCA](../planners/TDR_OBCA/README.md) | 12 | 12 | 12 | 5 | 5 | 2.508 | 17.050 | 142.112 |
| [TEB](../planners/TEB/README.md) | 12 | 12 | 11 | 8 | 7 | 2.522 | 15.522 | 85.995 |
| [TPCKC](../planners/TPCKC/README.md) | 5 | 5 | 5 | 5 | 5 | 14.593 | 9.775 | 122.684 |
| [TriangleArea](../planners/TriangleArea/README.md) | 11 | 11 | 9 | 4 | 2 | 11.199 | 11.801 | 150.585 |
| [VPF](../planners/VPF/README.md) | 3 | 3 | 2 | 3 | 2 | 121.022 | 19.290 | 91.299 |
| [WGRRT](../planners/WGRRT/README.md) | 11 | 11 | 6 | 5 | 2 | 7.623 | 32.492 | 178.060 |

Every count has denominator 12. Planner wall-time medians include every call, including failure and domain rejection; duration and smoothness condition on successful execution evaluation. FeedbackParking is applicable to cases 1–4 under its disclosed geometry adapter and rejects cases 5–12 before propagation. Thus its all-call median is dominated by domain checks, not successful planning. Its four applicable-call times are in the [raw records](../results/FeedbackParking/metrics.json).

FeedbackParking generates four native collision-free sampled paths; common tracking yields two zero-collision executions and no outcomes meeting the 1 cm-per-axis/1 degree terminal tolerance. These are outcomes of this adapted implementation and evaluator, not a disproof of the source method or its conditional convergence analysis.

## Terminal-tolerance sensitivity

Saved endpoint errors are reclassified without rerunning planners. Collision outcomes remain fixed.

| Position per axis | Heading | Available errors | Terminal | Joint |
|---|---:|---:|---:|---:|
| 0.005 m | 0.5 degrees | 242 | 132 | 107 |
| 0.01 m | 1 degrees | 242 | 179 | 141 |
| 0.02 m | 2 degrees | 242 | 206 | 163 |
| 0.05 m | 5 degrees | 242 | 236 | 183 |

See the [evaluation protocol](../evaluation/README.md), [archived timing limits](ENVIRONMENT.json), [new-run environment](../results/FeedbackParking/environment.json), and each planner README for source adaptations. `AuditPublishedResults` checks every MAT/JSON pair; `python tests/verify_result_hashes.py` verifies archived bytes (text endings normalized to LF).
