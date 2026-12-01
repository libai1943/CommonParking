# Method-family membership

The source paper determines the primary category. Interfaces and numerical adaptations are disclosed separately. Counts describe implementations, not family-level success probabilities.

## Geometric and analytical construction

BiRRT_HC, CC_PRM, LamirauxSmooth, LaumondRS, Sinusoid_RTR

5 implementations; 60 calls; 33 joint terminal/noncollision outcomes.

## State-space sampling and search

BL_Dijkstra, CPRM, HA_CG, HJBA, OSEHS, TEB, WGRRT

7 implementations; 84 calls; 29 joint terminal/noncollision outcomes.

## Numerical optimization

BOMP, DFTPAV_Path, DL_IAPS_PJSO, H_OBCA, IndirectOCP, LIOM, LatticeOCP, PointPotentialOCP, RITP, SE2_NMPC, TDR_OBCA, TPCKC, TriangleArea, VPF

14 implementations; 168 calls; 79 joint terminal/noncollision outcomes.

## Simulation-based motion generation

FeedbackParking

1 implementations; 12 calls; 0 joint terminal/noncollision outcomes.

The simulation adapter has a limited geometry domain: four applicable cases and eight explicit domain rejections. Knowledge-based GuidanceRules is only a separately tested mechanism example; its parallel-heading requirement excludes all 12 frozen tasks. No knowledge-based or learning-based common-evaluation coverage is claimed.
