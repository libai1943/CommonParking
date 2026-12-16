# CommonParking

**43 planners · 12 parking tasks · 5,736 timed attempts**

[Scenes](#parking-scenes) · [Overall results](#overall-results) · [Methods and publications](#methods-and-publications) · [Adaptations](#implementation-adaptations) · [Planner settings](protocol/README.md) · [Survey calculations](survey/README.md) · [Timing](#timing-and-repeatability) · [Scoring](#how-scoring-works) · [Case tables](#results-by-case) · [Run and verify](#run-and-verify) · [Download Excel](results/CommonParking.xlsx?raw=true)

CommonParking compares planning success, planning time and the quality of the executed maneuver on twelve static maps. The planner and the simulated vehicle have separate clocks. Only the closed-loop execution time enters the cost.

## Parking scenes

![The twelve parking scenes in survey Figure 9, with gray obstacles, a green starting vehicle, a red goal and blue planned footprints.](figures/survey-fig9.png)

**Survey Fig. 9.** Read left to right, then top to bottom. Gray polygons are obstacles. Green and red arrows show the initial and target headings. The blue line traces the rear-axle midpoint. Translucent rectangles show the physical vehicle about every 0.8 m along an open-loop path produced by hybrid A\* search and conjugate-gradient smoothing (HA&#42;+CG).

The [survey figure (PDF)](figures/survey-fig9.pdf) and the [case tables](#results-by-case) use the same HA&#42;+CG trial on each map. Each case plot pairs its footprints with the reference and tracked speeds.

Choose a task to see its map, maneuver and all 43 results. The [case catalog](cases/CaseCatalog.csv) lists the exact poses and scenario sources.

|01–04|05–08|09–12|
|---|---|---|
|[01 · Open slot](#case-01)|[05 · Four-car pocket](#case-05)|[09 · Pillar choice](#case-09)|
|[02 · Compact slot](#case-02)|[06 · Twin pillars](#case-06)|[10 · Wall-side bay](#case-10)|
|[03 · Skewed neighbors](#case-03)|[07 · End bay](#case-07)|[11 · Tandem carport](#case-11)|
|[04 · Angled bay](#case-04)|[08 · Post enclosure](#case-08)|[12 · Offset doorway](#case-12)|

## Overall results

**○** At least one source for this implementation is among the **167** studies discussed in the survey. **×** Its sources appear only in the wider collection of **805**. There are 30 planners marked ○ and 13 marked ×. Planner names open their code folders.

| Column | How to read it |
|---|---|
| Solved · Success | Valid open-loop plans divided by all attempts. The 28 deterministic planners ran once per task (12 attempts each). The 15 stochastic planners ran 30 times per task (360 attempts each). |
| Clear | Count of admitted plans whose simulated execution had no contact. The denominator is all admitted plans. Final-pose accuracy remains part of cost. |
| Plan s | Mean wall time over **all** attempts, including failures and overruns. It includes the full measured cost of any reused case-specific search, swept-body check or HJBA guidance. See [timing](#timing-and-repeatability). |
| Execution s | Simulated time from the first vehicle state through completion of tracking and any stop at the end. Average valid trials within each case, then give solved cases equal weight. |
| Loss % | For each valid attempt, compute **100 × max(J − J<sub>best</sub>, C) / J<sub>best</sub>**. C is the full contact charge. J<sub>best</sub> is the lowest contact-free cost observed in the same case across all planners and trials. Average within each case, then give equal weight to each case with a valid result. Lower is better. |
| Cases | Number of cases that contribute to mean loss. A zero loss counts. A case with no valid output contributes to the failure rate and stays out of the loss mean. |

**5,296 of 5,736 attempts returned valid plans.** The open-loop checks rejected 9 submissions for contact. The [starting-state audit](results/initial_states.json) covers all 43 planners. Every scored reference starts from rest with straight front wheels. The [input checks](results/input_checks.json) compare submitted poses with the timed reference and verify changes in speed and steering for each planner.

|Planner|Family|Survey|Solved|Success|Clear|Plan s|Execution s|Loss %|Cases|
|---|---|:---:|---:|---:|---:|---:|---:|---:|---:|
|[BiRRT_HC](planners/BiRRT_HC)|Geometric|○|359/360|99.7%|358/359|0.496|35.024|211.86|12/12|
|[BiRRT_HCR](planners/BiRRT_HCR)|Geometric|×|340/360|94.4%|340/340|6.910|47.824|322.86|12/12|
|[CC_PRM](planners/CC_PRM)|Geometric|○|360/360|100.0%|360/360|1.522|44.239|285.00|12/12|
|[LamirauxSmooth](planners/LamirauxSmooth)|Geometric|○|360/360|100.0%|360/360|13.570|147.262|1,063.86|12/12|
|[LaumondRS](planners/LaumondRS)|Geometric|○|360/360|100.0%|360/360|6.409|36.318|210.47|12/12|
|[RTR_TTS](planners/RTR_TTS)|Geometric|×|326/360|90.6%|324/326|1.978|158.253|1,288.60|12/12|
|[Sinusoid_RTR](planners/Sinusoid_RTR)|Geometric|○|199/360|55.3%|199/199|3.098|102.954|785.81|12/12|
|[BIAGT](planners/BIAGT)|Sampling and search|×|11/12|91.7%|11/11|10.089|48.804|328.68|11/12|
|[BicchiTangents](planners/BicchiTangents)|Sampling and search|×|10/12|83.3%|10/10|0.191|25.856|129.50|10/12|
|[BL_Dijkstra](planners/BL_Dijkstra)|Sampling and search|○|11/12|91.7%|11/11|19.822|82.081|724.36|11/12|
|[CPRM](planners/CPRM)|Sampling and search|○|347/360|96.4%|344/347|12.575|50.896|381.64|12/12|
|[DPGrid](planners/DPGrid)|Sampling and search|×|11/12|91.7%|11/11|30.160|22.824|117.36|11/12|
|[GraphBellman](planners/GraphBellman)|Sampling and search|×|1/12|8.3%|1/1|24.121|41.922|348.29|1/12|
|[HA&#42;+CG](planners/HA_CG)|Sampling and search|○|12/12|100.0%|12/12|6.638|25.895|123.96|12/12|
|[HJBA](planners/HJBA)|Sampling and search|○|360/360|100.0%|360/360|52.472|37.123|225.19|12/12|
|[OSEHS](planners/OSEHS)|Sampling and search|○|9/12|75.0%|9/9|30.419|27.931|140.31|9/12|
|[RRTStarConnect](planners/RRTStarConnect)|Sampling and search|○|360/360|100.0%|360/360|0.359|39.741|248.97|12/12|
|[SmoothBiRRT](planners/SmoothBiRRT)|Sampling and search|×|265/360|73.6%|265/265|40.286|46.633|322.81|11/12|
|[TEB](planners/TEB)|Sampling and search|○|360/360|100.0%|360/360|32.389|25.611|121.72|12/12|
|[WGRRT](planners/WGRRT)|Sampling and search|○|354/360|98.3%|354/354|2.447|53.319|372.92|12/12|
|[AnytimePSRO](planners/AnytimePSRO)|Numerical optimization|×|12/12|100.0%|11/12|15.001|12.617|66.82|12/12|
|[BOMP](planners/BOMP)|Numerical optimization|○|12/12|100.0%|8/12|27.735|16.646|334.56|12/12|
|[DFTPAV_Path](planners/DFTPAV_Path)|Numerical optimization|○|6/12|50.0%|6/6|14.918|20.411|82.64|6/12|
|[DL_IAPS_PJSO](planners/DL_IAPS_PJSO)|Numerical optimization|○|12/12|100.0%|12/12|14.199|44.617|285.63|12/12|
|[Eta3](planners/Eta3)|Numerical optimization|×|10/12|83.3%|8/10|40.858|14.968|208.84|10/12|
|[H_OBCA](planners/H_OBCA)|Numerical optimization|○|12/12|100.0%|6/12|17.370|13.614|398.09|12/12|
|[HyperplaneOCP](planners/HyperplaneOCP)|Numerical optimization|×|11/12|91.7%|11/11|32.217|10.639|1.64|11/12|
|[IndirectOCP](planners/IndirectOCP)|Numerical optimization|○|9/12|75.0%|9/9|23.055|10.541|0.85|9/12|
|[KinoDeform](planners/KinoDeform)|Numerical optimization|×|332/360|92.2%|332/332|7.546|34.380|203.75|12/12|
|[LIOM](planners/LIOM)|Numerical optimization|○|7/12|58.3%|7/7|85.697|24.159|134.51|7/12|
|[PointPotentialOCP](planners/PointPotentialOCP)|Numerical optimization|○|8/12|66.7%|5/8|39.036|11.271|316.24|8/12|
|[RITP](planners/RITP)|Numerical optimization|○|12/12|100.0%|11/12|6.566|41.260|292.32|12/12|
|[SE2_NMPC](planners/SE2_NMPC)|Numerical optimization|○|10/12|83.3%|10/10|45.021|10.338|7.54|10/12|
|[SLiFS](planners/SLiFS)|Numerical optimization|×|12/12|100.0%|12/12|19.765|26.138|146.91|12/12|
|[STC](planners/STC)|Numerical optimization|×|8/12|66.7%|8/8|12.287|26.785|734.15|8/12|
|[TDR_OBCA](planners/TDR_OBCA)|Numerical optimization|○|11/12|91.7%|8/11|37.050|19.347|345.53|11/12|
|[TPCKC](planners/TPCKC)|Numerical optimization|○|7/12|58.3%|6/7|65.867|10.162|188.30|7/12|
|[TriangleArea](planners/TriangleArea)|Numerical optimization|○|12/12|100.0%|11/12|20.087|12.606|79.16|12/12|
|[VPF](planners/VPF)|Numerical optimization|○|12/12|100.0%|12/12|24.422|15.731|43.20|12/12|
|[GuidanceRules](planners/GuidanceRules)|Knowledge-based|○|1/12|8.3%|1/1|0.030|16.597|62.28|1/12|
|[FeedbackParking](planners/FeedbackParking)|Simulation-based|○|4/12|33.3%|4/4|5.923|54.180|519.16|4/12|
|[NeuralFieldParking](planners/NeuralFieldParking)|Simulation-based|○|12/12|100.0%|12/12|6.633|39.624|241.48|12/12|
|[HOPE](planners/HOPE)|Learning-based|○|349/360|96.9%|347/349|5.530|135.207|951.99|12/12|

[Back to scenes](#parking-scenes) · [Case tables](#results-by-case) · [How scoring works](#how-scoring-works)

## Methods and publications

Each row identifies the motion-generation mechanism and links to the source by DOI. The family follows the main contribution of the paper. A method can use a numerical refinement step while belonging to another family. For example, HA&#42;+CG uses search to find a route and optimization to refine it. The [mesh list](scoring/mesh_methods.json) separately identifies all 21 implementations evaluated at 400 optimization configurations.

[Geometric](#geometric) · [Sampling and search](#sampling-and-search) · [Numerical optimization](#numerical-optimization) · [Knowledge-based](#knowledge-based) · [Simulation-based](#simulation-based) · [Learning-based](#learning-based)

### Geometric

|Planner|Survey|Mechanism|Publication|
|---|:---:|---|---|
|[BiRRT_HC](planners/BiRRT_HC)|○|Bidirectional RRT\* connects poses with hybrid-curvature steering that permits curvature jumps at gear changes.|[Holger Banzhaf et al., “Hybrid curvature steer: A novel extend function for sampling-based nonholonomic motion planning in tight environments,” IEEE International Conference on Intelligent Transportation Systems, 2017.](https://doi.org/10.1109/ITSC.2017.8317757)|
|[BiRRT_HCR](planners/BiRRT_HCR)|×|Bidirectional RRT\* uses steering curves that preserve curvature and its rate of change within each driving direction.|[Holger Banzhaf et al., “From G2 to G3 continuity: Continuous curvature rate steering functions for sampling-based nonholonomic motion planning,” IEEE Intelligent Vehicles Symposium, 2018.](https://doi.org/10.1109/IVS.2018.8500653)|
|[CC_PRM](planners/CC_PRM)|○|A directed probabilistic roadmap links sampled poses with continuous-curvature steering curves.|[Thierry Fraichard and Alexis Scheuer, “From Reeds and Shepp's to continuous-curvature paths,” IEEE Transactions on Robotics, 2004.](https://doi.org/10.1109/TRO.2004.833789)|
|[LamirauxSmooth](planners/LamirauxSmooth)|○|Canonical curves preserve continuous steering along the shared guide and allow random shortcuts when time permits.|[Florent Lamiraux and Jean-Paul Laumond, “Smooth motion planning for car-like vehicles,” IEEE Transactions on Robotics and Automation, 2001.](https://doi.org/10.1109/70.954762)|
|[LaumondRS](planners/LaumondRS)|○|Recursive subdivision fits Reeds–Shepp connections to the shared geometric guide before an optional random shortening step.|[Jean-Paul Laumond et al., “A motion planner for nonholonomic mobile robots,” IEEE Transactions on Robotics and Automation, 1994.](https://doi.org/10.1109/70.326564)|
|[RTR_TTS](planners/RTR_TTS)|×|Rotation and translation trees find a geometric route that local steering curves approximate with continuous curvature.|[Domokos Kiss and Gábor Tevesz, “Autonomous path planning for road vehicles in narrow environments: An efficient continuous curvature approach,” Journal of Advanced Transportation, 2017.](https://doi.org/10.1155/2017/2521638)|
|[Sinusoid_RTR](planners/Sinusoid_RTR)|○|An RTR obstacle planner supplies intermediate poses that a three-stage sinusoidal steering law connects recursively.|[Steering law — Richard M. Murray and S. Shankar Sastry, “Steering nonholonomic systems using sinusoids,” IEEE Conference on Decision and Control, 1990.](https://doi.org/10.1109/CDC.1990.203994)<br><br>[RTR adapter — Domokos Kiss and Gábor Tevesz, “Autonomous path planning for road vehicles in narrow environments: An efficient continuous curvature approach,” Journal of Advanced Transportation, 2017.](https://doi.org/10.1155/2017/2521638)|

### Sampling and search

|Planner|Survey|Mechanism|Publication|
|---|:---:|---|---|
|[BIAGT](planners/BIAGT)|×|Two guided trees expand steering and gear choices from the start and goal to construct the static parking path.|[Yebin Wang, Emma Hansen, and Heejin Ahn, “Hierarchical planning for autonomous parking in dynamic environments,” IEEE Transactions on Control Systems Technology, 2024.](https://doi.org/10.1109/TCST.2024.3367468)|
|[BicchiTangents](planners/BicchiTangents)|×|A graph of obstacle-supported circular arcs and common tangents yields a bounded-curvature path.|[Antonio Bicchi, Giuseppe Casalino, and Corrado Santilli, “Planning shortest bounded-curvature paths for a class of nonholonomic vehicles among obstacles,” IEEE International Conference on Robotics and Automation, 1995.](https://doi.org/10.1109/ROBOT.1995.525466)|
|[BL_Dijkstra](planners/BL_Dijkstra)|○|A direction-indexed search propagates six controls, minimizing reversals and breaking ties by path length.|[Jérôme Barraquand and Jean-Claude Latombe, “Nonholonomic multibody mobile robots: Controllability and motion planning in the presence of obstacles,” Algorithmica, 1993.](https://doi.org/10.1007/BF01891837)|
|[CPRM](planners/CPRM)|○|A two-level roadmap is customized to the turning radius, checked lazily along candidate routes and smoothed with cubic B-splines when feasible.|[Guang Song and Nancy M. Amato, “Randomized motion planning for car-like robots with C-PRM,” IEEE/RSJ International Conference on Intelligent Robots and Systems, 2001.](https://doi.org/10.1109/IROS.2001.973333)|
|[DPGrid](planners/DPGrid)|×|Backward dynamic programming propagates maneuver costs over a pose grid refined near the goal.|[Georg Schildbach and Francesco Borrelli, “A dynamic programming approach for nonholonomic vehicle maneuvering in tight environments,” IEEE Intelligent Vehicles Symposium, 2016.](https://doi.org/10.1109/IVS.2016.7535379)|
|[GraphBellman](planners/GraphBellman)|×|A graph solver interpolates the Bellman value function over finite elements for forward and reverse driving modes.|[Mattia Laurini, Luca Consolini, and Marco Locatelli, “A graph-based algorithm for optimal control of switched systems: An application to car parking,” IEEE Transactions on Automatic Control, 2021.](https://doi.org/10.1109/TAC.2021.3060706)|
|[HA&#42;+CG](planners/HA_CG)|○|A hybrid A\* search connects continuous vehicle poses, then conjugate-gradient optimization smooths the path.|[Dmitri Dolgov et al., “Path planning for autonomous vehicles in unknown semi-structured environments,” International Journal of Robotics Research, 2010.](https://doi.org/10.1177/0278364909359210)|
|[HJBA](planners/HJBA)|○|Hamilton–Jacobi reachability identifies safe intermediate states for bidirectional A\* search.|[Xuemin Chi et al., “Fast path planning for autonomous vehicle parking with safety-guarantee using Hamilton-Jacobi reachability,” IEEE Transactions on Vehicular Technology, 2026.](https://doi.org/10.1109/TVT.2026.3677282)|
|[OSEHS](planners/OSEHS)|○|An orientation-aware chain of free-space circles guides a heuristic search over forward and reverse motions.|[Chao Chen, Markus Rickert, and Alois Knoll, “Path planning with orientation-aware space exploration guided heuristic search for autonomous parking and maneuvering,” IEEE Intelligent Vehicles Symposium, 2015.](https://doi.org/10.1109/IVS.2015.7225838)|
|[RRTStarConnect](planners/RRTStarConnect)|○|Two sampling trees use RRT\* rewiring and Reeds–Shepp connections to improve the path between the start and goal.|[Sebastian Klemm et al., “RRT\*-Connect: Faster, asymptotically optimal motion planning,” IEEE International Conference on Robotics and Biomimetics, 2015.](https://doi.org/10.1109/ROBIO.2015.7419012)|
|[SmoothBiRRT](planners/SmoothBiRRT)|×|A third tree smooths paths from bidirectional RRT\* and feeds improved nodes back into the search.|[Jyun-Hao Jhang, Feng-Li Lian, and Yu-Hsiang Hao, “Forward and backward motion planning for autonomous parking using smooth-feedback bidirectional rapidly-exploring random trees\* with pattern cost penalty,” IEEE International Conference on Automation Science and Engineering, 2020.](https://doi.org/10.1109/CASE48305.2020.9216968)|
|[TEB](planners/TEB)|○|The planner explores distinct route topologies and optimizes vehicle states and time intervals along each elastic band.|[Christoph Rösmann, Frank Hoffmann, and Torsten Bertram, “Integrated online trajectory planning and optimization in distinctive topologies,” Robotics and Autonomous Systems, 2017.](https://doi.org/10.1016/j.robot.2016.11.007)|
|[WGRRT](planners/WGRRT)|○|Geometric waypoints guide a bidirectional kinematic tree search, followed by graph pruning, value iteration and path shortening.|[Yebin Wang, Devesh K. Jha, and Yukiyasu Akemi, “A two-stage RRT path planner for automated parking,” IEEE International Conference on Automation Science and Engineering, 2017.](https://doi.org/10.1109/COASE.2017.8256153)|

### Numerical optimization

|Planner|Survey|Mechanism|Publication|
|---|:---:|---|---|
|[AnytimePSRO](planners/AnytimePSRO)|×|It refines trajectories within pose trust regions using triangle-area constraints and retains the lowest-cost candidate found so far.|[Xiaoming Chen et al., “An anytime trajectory optimizer for accurately parking an autonomous vehicle in tiny spaces,” IEEE Transactions on Vehicular Technology, 2025.](https://doi.org/10.1109/TVT.2025.3539446)|
|[BOMP](planners/BOMP)|○|A pseudospectral optimal control problem uses dual certificates from a lower-level separation problem to enforce obstacle clearance.|[Shenglei Shi et al., “A bilevel optimal motion planning (BOMP) model with application to autonomous parking,” International Journal of Intelligent Robotics and Applications, 2019.](https://doi.org/10.1007/s41315-019-00109-z)|
|[DFTPAV_Path](planners/DFTPAV_Path)|○|A differential-flatness formulation optimizes quintic segments, durations and gear changes, then exports the geometric path.|[Zhichao Han et al., “An efficient spatial-temporal trajectory planner for autonomous vehicles in unstructured environments,” IEEE Transactions on Intelligent Transportation Systems, 2024.](https://doi.org/10.1109/TITS.2023.3315320)|
|[DL_IAPS_PJSO](planners/DL_IAPS_PJSO)|○|Iterative anchor adjustment smooths the path before a piecewise-jerk optimization assigns speed along it.|[Jinyun Zhou et al., “Autonomous driving trajectory optimization with dual-loop iterative anchoring path smoothing and piecewise-jerk speed optimization,” IEEE Robotics and Automation Letters, 2021.](https://doi.org/10.1109/LRA.2020.3045925)|
|[Eta3](planners/Eta3)|×|The planner optimizes seventh-degree η³-splines for path length, curvature and curvature variation under clearance constraints.|[Gabriele Lini, Aurelio Piazzi, and Luca Consolini, “Multi-optimization of η³-splines for autonomous parking,” IEEE Conference on Decision and Control and European Control Conference, 2011.](https://doi.org/10.1109/CDC.2011.6161095)|
|[H_OBCA](planners/H_OBCA)|○|A hybrid A\* search initializes trajectory optimization with dual constraints enforcing separation between the vehicle and obstacles.|[Parking algorithm — Xiaojing Zhang et al., “Autonomous parking using optimization-based collision avoidance,” IEEE Conference on Decision and Control, 2018.](https://doi.org/10.1109/CDC.2018.8619433)<br><br>[Dual formulation — Xiaojing Zhang, Alexander Liniger, and Francesco Borrelli, “Optimization-based collision avoidance,” IEEE Transactions on Control Systems Technology, 2021.](https://doi.org/10.1109/TCST.2019.2949540)|
|[HyperplaneOCP](planners/HyperplaneOCP)|×|An optimal control problem places separating hyperplanes between the vehicle polygon and each obstacle.|[Jiayu Fan, Nikolce Murgovski, and Jun Liang, “Efficient optimization-based trajectory planning for unmanned systems in confined environments,” IEEE Transactions on Intelligent Transportation Systems, 2024.](https://doi.org/10.1109/TITS.2024.3436045)|
|[IndirectOCP](planners/IndirectOCP)|○|The planner solves a state–costate boundary value problem to balance maneuver duration and obstacle proximity.|[Edoardo Pagot et al., “Fast planning and tracking of complex autonomous parking maneuvers with optimal control and pseudo-neural networks,” IEEE Access, 2023.](https://doi.org/10.1109/ACCESS.2023.3330431)|
|[KinoDeform](planners/KinoDeform)|×|Two trees explore vehicle states and a variational trajectory deformation connects selected branches.|[Florent Lamiraux, Etienne Ferré, and Erwan Vallée, “Kinodynamic motion planning: Connecting exploration trees using trajectory optimization methods,” IEEE International Conference on Robotics and Automation, 2004.](https://doi.org/10.1109/robot.2004.1308894)|
|[LIOM](planners/LIOM)|○|The optimizer builds safe corridors for vehicle-covering discs and iteratively penalizes residuals in the motion and geometry equations.|[Bai Li et al., “Optimization-based trajectory planning for autonomous parking with irregularly placed obstacles: A lightweight iterative framework,” IEEE Transactions on Intelligent Transportation Systems, 2022.](https://doi.org/10.1109/TITS.2021.3109011)|
|[PointPotentialOCP](planners/PointPotentialOCP)|○|A minimum-time optimal control problem uses signed potentials to keep obstacle points outside the vehicle footprint.|[Konstantin Kondak and Günter Hommel, “Computation of time optimal movements for autonomous parking of non-holonomic mobile platforms,” IEEE International Conference on Robotics and Automation, 2001.](https://doi.org/10.1109/ROBOT.2001.933030)|
|[RITP](planners/RITP)|○|Differential flatness enables iterative polynomial path optimization with collision-driven reweighting, followed by a quintic timing law.|[Zhouheng Li et al., “A rapid iterative trajectory planning method for automated parking through differential flatness,” Robotics and Autonomous Systems, 2024.](https://doi.org/10.1016/j.robot.2024.104816)|
|[SE2_NMPC](planners/SE2_NMPC)|○|A nonlinear predictive control formulation optimizes the time step and vehicle states using rotation-aware heading differences.|[Christoph Rösmann, Artemi Makarow, and Torsten Bertram, “Online motion planning based on nonlinear model predictive control with non-Euclidean rotation groups,” European Control Conference, 2021.](https://doi.org/10.23919/ECC54610.2021.9654872)|
|[SLiFS](planners/SLiFS)|×|Successive quadratic programs linearize constraints in a lifted vehicle model and update the feasible trajectory.|[Chaoyi Sun et al., “A successive linearization in feasible set algorithm for vehicle motion planning in unstructured and low-speed scenarios,” IEEE Transactions on Intelligent Transportation Systems, 2022.](https://doi.org/10.1109/TITS.2020.3041075)|
|[STC](planners/STC)|×|The planner constructs fixed safe corridors around the initial path and constrains vehicle-covering discs to those corridors during optimization.|[Bai Li et al., “Maneuver planning for automatic parking with safe travel corridors: A numerical optimal control approach,” European Control Conference, 2020.](https://doi.org/10.23919/ECC51009.2020.9143786)|
|[TDR_OBCA](planners/TDR_OBCA)|○|A time profile and distance-based dual initialization seed a nonlinear trajectory optimization with dual collision constraints.|[Runxin He et al., “TDR-OBCA: A reliable planner for autonomous driving in free-space environment,” American Control Conference, 2021.](https://doi.org/10.23919/ACC50511.2021.9483020)|
|[TPCKC](planners/TPCKC)|○|The optimizer accumulates key obstacle constraints across successive trajectory solves.|[Zijun Guo et al., “Fast optimization-based trajectory planning with cumulative key constraints for automated parking in unstructured environments,” IEEE Transactions on Vehicular Technology, 2025.](https://doi.org/10.1109/TVT.2025.3555954)|
|[TriangleArea](planners/TriangleArea)|○|A minimum-time optimal control problem uses triangle-area inequalities to separate vehicle and obstacle polygons.|[Bai Li and Zhijiang Shao, “A unified motion planning method for parking an autonomous vehicle in the presence of irregularly placed obstacles,” Knowledge-Based Systems, 2015.](https://doi.org/10.1016/j.knosys.2015.04.016)|
|[VPF](planners/VPF)|○|Virtual protection frames and corner connectors bound the swept vehicle footprint between adjacent trajectory samples.|[Zhiming Zhang et al., “A guaranteed collision-free trajectory planning method for autonomous parking,” IET Intelligent Transport Systems, 2021.](https://doi.org/10.1049/itr2.12028)|

### Knowledge-based

|Planner|Survey|Mechanism|Publication|
|---|:---:|---|---|
|[GuidanceRules](planners/GuidanceRules)|○|A guidance rule sets a straight preparation move followed by two reverse arcs with opposite steering angles.|[Jiyuan Tan et al., “Guidance control for parallel parking tasks,” IEEE/CAA Journal of Automatica Sinica, 2020.](https://doi.org/10.1109/JAS.2019.1911855)|

### Simulation-based

|Planner|Survey|Mechanism|Publication|
|---|:---:|---|---|
|[FeedbackParking](planners/FeedbackParking)|○|Four feedback phases generate a parking maneuver relative to the aisle direction and an exit corner.|[Letian Lin and J. Jim Zhu, “Path planning for autonomous car parking,” ASME Dynamic Systems and Control Conference, 2018.](https://doi.org/10.1115/DSCC2018-9195)|
|[NeuralFieldParking](planners/NeuralFieldParking)|○|Neural activity spreads through a pose grid, guiding the vehicle toward the goal while obstacles inhibit nearby cells.|[Simon X. Yang and Max Q.-H. Meng, “Real-time collision-free motion planning of a mobile robot using a neural dynamics-based approach,” IEEE Transactions on Neural Networks, 2003.](https://doi.org/10.1109/TNN.2003.820618)|

### Learning-based

|Planner|Survey|Mechanism|Publication|
|---|:---:|---|---|
|[HOPE](planners/HOPE)|○|A reinforcement learning policy masks unsafe actions and connects to the goal with Reeds–Shepp curves.|[Mingyang Jiang et al., “HOPE: A reinforcement learning-based hybrid policy path planner for diverse parking scenarios,” IEEE Transactions on Intelligent Transportation Systems, 2025.](https://doi.org/10.1109/TITS.2025.3550417)|

## Implementation adaptations

The [configuration guide](protocol/README.md#settings-and-adaptations-by-planner) links each implementation to its defaults, numerical overrides, repeat count, charged input and collision samples. The [survey calculations](survey/README.md) reproduce Table II from these same trial records.

The [source papers](#methods-and-publications) describe the planning mechanisms. The table below records how each implementation handles these tasks. Each row links to the executable planner. The same vehicle limits, physical footprint and 1 cm planning allowance apply on every map. Settings were chosen on these twelve tasks to help the methods return usable motions and then held fixed across the maps. These results measure the implementations under those settings.

**Shared search** identifies calls charged for a stored hybrid A* search path. **400 poses** identifies the uniform time mesh used to check optimization outputs. Other methods submit their own discrete poses. See the [settings](protocol/selected_settings.json), [search records](protocol/shared_search.json) and [mesh registry](scoring/mesh_methods.json).

|Planner|Survey|Shared search|400 poses|Implementation on these tasks|
|---|:---:|:---:|:---:|---|
|[BiRRT_HC](planners/BiRRT_HC)|○|No|No|Use a curvature-rate parameter of 0.17857 and retain native curvature for path timing. Apply the common body allowance once.|
|[BiRRT_HCR](planners/BiRRT_HCR)|×|No|No|Set the rate parameter to 1.5, sample collisions every 0.04 m and use the sampled curvature in speed assignment.|
|[CC_PRM](planners/CC_PRM)|○|No|No|Use up to 30,000 roadmap nodes, 24 neighbors and an endpoint sampling bias of 0.35. Pass native curvature to the timing stage.|
|[LamirauxSmooth](planners/LamirauxSmooth)|○|Yes|No|Supply the geometric guide at 0.3 m spacing. Apply canonical continuous-steering connections and shortcut attempts to this guide.|
|[LaumondRS](planners/LaumondRS)|○|Yes|No|Supply the geometric guide at 0.3 m spacing. Recursively fit the connections and include stops for steering changes during time assignment.|
|[RTR_TTS](planners/RTR_TTS)|×|No|No|Allow 60 s for the geometric route and 35 s for subdivision. Sample collision checks at 0.05 m and output at 0.03 m.|
|[Sinusoid_RTR](planners/Sinusoid_RTR)|○|No|No|Use the rotation–translation guide for obstacle routing. Limit the steering parameter to 0.98 and subdivide before applying the common path clock.|
|[BIAGT](planners/BIAGT)|×|No|No|Use a 0.35 m extension, 0.04 m collision sampling and a 5 m search padding on the static map.|
|[BicchiTangents](planners/BicchiTangents)|×|No|No|Construct arcs for the common turning radius, sample the output at 0.02 m and allow stationary steering between incompatible segments.|
|[BL_Dijkstra](planners/BL_Dijkstra)|○|No|No|Use the benchmark rear axle and steering bounds when propagating the six actions. Export the resulting poses in gear order for path timing.|
|[CPRM](planners/CPRM)|○|No|No|Use 1,200 control nodes and 24 neighbors, with up to 400 query neighbors. Time the resulting sampled curve under the vehicle limits.|
|[DPGrid](planners/DPGrid)|×|No|No|Refine to 0.1 m near the target, cap the search at 40 layers and export poses at 0.03 m spacing. Anchor the departure arc at the prescribed pose and apply angular tolerance at the internal grid join.|
|[GraphBellman](planners/GraphBellman)|×|No|No|Use 0.4 m spacing, 48 heading bins and a 0.4 s policy step. Limit the rollout to 2,000 steps.|
|[HA&#42;+CG](planners/HA_CG)|○|Yes|Yes|Refine search arcs by conjugate gradients. Match the endpoints of each gear segment by integrating the reconstructed curvature, then limit speed by steering rate, acceleration and braking.|
|[HJBA](planners/HJBA)|○|No|No|Charge the complete reachable-set and safe-candidate preparation to each attempt. Run the bidirectional search with up to eight workers and allow steering stops in the path clock.|
|[OSEHS](planners/OSEHS)|○|No|No|Sample 24 circle directions. Decrease the step factor from 0.5 to 0.0625 and enforce a minimum step of 0.015 m.|
|[RRTStarConnect](planners/RRTStarConnect)|○|No|No|Use the shared vehicle turning radius and body footprint for tree connections. Allow stopped steering when assigning time to the resulting path.|
|[SmoothBiRRT](planners/SmoothBiRRT)|×|No|No|Use the 4 × 2 cover with no extra mirror allowance. Preserve the third-tree smoothing stage and time its path with steering stops.|
|[TEB](planners/TEB)|○|Yes|Yes|Build an initial finite-rate band from the search arcs, with stops at reversals. Use weights of 100,000,000 for actuator limits, 1,000,000 for dynamics and 100,000 for obstacles, with ten LM iterations per configured stage.|
|[WGRRT](planners/WGRRT)|○|No|No|Add 100 nodes per stage up to 500, using an 8 m neighborhood for the waypoint graph. Time the resulting path with steering stops.|
|[AnytimePSRO](planners/AnytimePSRO)|×|Yes|Yes|Use 400 poses and a minimum interval of 0.001 s. Allow ten outer updates, retaining a completed incumbent during refinement.|
|[BOMP](planners/BOMP)|○|Yes|Yes|Warm-start both the trajectory and separation variables. Keep 31 pseudospectral nodes and interpolate to 400 uniformly timed obstacle checks.|
|[DFTPAV_Path](planners/DFTPAV_Path)|○|Yes|Yes|Reserve curvature with a factor of 0.85 and use feasibility and obstacle weights of 5,000,000 and 1,000,000. Export the path for common timing.|
|[DL_IAPS_PJSO](planners/DL_IAPS_PJSO)|○|Yes|Yes|Place guide samples at 0.05 m spacing, shrink colliding anchor regions by a factor of 0.9 and retain the piecewise-jerk speed solution.|
|[Eta3](planners/Eta3)|×|Yes|Yes|Fit the spline using 399 intervals and up to 600 iterations. Pass sampled curvature to the path timing stage.|
|[H_OBCA](planners/H_OBCA)|○|Yes|Yes|Use the buffered vehicle polygon with zero additional optimizer gap. Initialize the dual collision constraints along the guide.|
|[HyperplaneOCP](planners/HyperplaneOCP)|×|Yes|Yes|Initialize the separating planes on a reconstructed, rate-bounded search path with straight wheels at both ends. Use 399 intervals and a 90 s native solver CPU limit.|
|[IndirectOCP](planners/IndirectOCP)|○|Yes|Yes|Fix the initial steering angle to zero in the boundary-value problem and leave terminal steering free. Stretch the gear-run starting profile by 1.15 and use barrier parameters 0.1 and 0.003.|
|[KinoDeform](planners/KinoDeform)|×|No|Yes|Set tree propagation to 0.04, limit deformation to 15 s per configured solve and export the deformation mesh for checking.|
|[LIOM](planners/LIOM)|○|Yes|Yes|Use a 4 × 2 disc cover, a finite-rate lift of the unmodified search arcs for the first corridor, 0.1 m expansion steps and up to 12 outer updates.|
|[PointPotentialOCP](planners/PointPotentialOCP)|○|Yes|Yes|Initialize the full IPOPT problem with the guide and use signed maximum potentials with a target of 1,200 obstacle samples.|
|[RITP](planners/RITP)|○|Yes|Yes|Fit separate forward and reverse segments with a maximum polynomial degree of 20. Retain the time law generated after the geometry update.|
|[SE2_NMPC](planners/SE2_NMPC)|○|Yes|Yes|Initialize the 399 intervals with a finite-rate steering profile ending at zero. Use the rear axle, wrapped heading differences and the prescribed start and goal.|
|[SLiFS](planners/SLiFS)|×|Yes|Yes|Use the 4 × 2 vehicle cover and 400 poses. Linearize obstacle constraints in the lifted model with up to 600 iterations.|
|[STC](planners/STC)|×|Yes|Yes|Fit corridors to a 4 × 2 vehicle cover, using 0.03 m expansion steps and a 3 m extent. Keep these corridors fixed during the solve.|
|[TDR_OBCA](planners/TDR_OBCA)|○|Yes|Yes|Use a strictly positive separation parameter of 0.000001 in the dual formulation with the common body allowance.|
|[TPCKC](planners/TPCKC)|○|Yes|Yes|Start each outer solve from the initial profile with the enlarged key-constraint set. Use up to 12 outer solves and a positive dual distance of 0.000001.|
|[TriangleArea](planners/TriangleArea)|○|Yes|Yes|Eliminate explicit corner variables, retain the native area margin of 0.01 and apply no additional distance margin beyond the buffered body.|
|[VPF](planners/VPF)|○|Yes|Yes|Start from a gear-run profile, impose the configured jerk limit of 20 and retain the corner connectors between consecutive protection frames.|
|[GuidanceRules](planners/GuidanceRules)|○|No|No|Fit the two reverse arcs to the requested heading with unequal arc angles. Retain the straight preparation move and the two-arc sequence.|
|[FeedbackParking](planners/FeedbackParking)|○|No|No|Express the four phases in the local aisle frame. Resample the returned gear runs at 0.001 m, retaining the native reversal points.|
|[NeuralFieldParking](planners/NeuralFieldParking)|○|No|No|Discretize heading into 36 bins, interpolate field values and cap propagation at 10,000 ticks. Prepare the neighborhood topology inside every timed call.|
|[HOPE](planners/HOPE)|○|No|No|Use the released HOPE_SAC1.pt policy on the CPU. Convert each map to the policy frame with 10 m padding and cap the rollout at 2,000 steps. Include map setup and reset in every trial.|

## How scoring works

### What counts as a solution

1. **Finish the solver stage within 100 s.** The planner must report a complete result that meets the applicable solver termination or progress criterion. A candidate left in memory after a failed solve cannot qualify on that basis alone. The [output adapter](scoring/ExportSceneReferences.m) reads the underlying solver flag when a wrapper combines convergence with a separate quality test. The trial record preserves the wrapper status and the benchmark decision. [Solver flags and dense diagnostics](results/solver_flags.json) document all four accepted plans with a negative wrapper status. In Cases 2, 10, 11 and 12, PointPotentialOCP returned flag 1. Its separate 3,193-sample potential check exceeded its tolerance. The physical rectangle cleared all 400 submitted poses. Closed-loop contact is charged separately.
2. **Connect the prescribed poses.** The submitted start pose and the timed reference must match the task start within 10⁻⁶ in metres and radians, with starting speed within 10⁻⁶ m/s of zero. At the open-loop goal the absolute error must be at most 5 cm in each coordinate and at most 1° in wrapped heading. The final speed must be within 0.01 m/s of rest. The [validity checks](scoring/local_tracking.py) reject malformed samples, disconnected segments, impossible travel times and motion limits exceeded beyond the common numerical tolerance of 0.001 in each quantity’s SI units. The initial state has the stricter tolerances given here.
3. **Check the start and the submitted footprints.** The timed reference must start with the front wheels straight (numerical tolerance 10⁻⁶ rad). Any contact at a submitted configuration disqualifies the plan. A rejected trial contributes its planning time and receives no execution cost or loss.
4. **Track and score.** Execute an accepted reference from the prescribed pose with zero speed and steering. Contact during tracking increases cost. Only runs with no detected contact in either check can supply a case reference.

The vehicle has a 2.8 m wheelbase, 0.96 m front overhang, 0.929 m rear overhang and 1.942 m width. Speed is bounded by 2.5 m/s in either direction, acceleration by 1 m/s², steering angle by 0.7 rad and steering rate by 0.5 rad/s. Planners receive a 1 cm allowance on each side. Both collision tests use the uninflated physical rectangle.

### Which configurations are checked

| Stage | Samples and interpretation |
|---|---|
| Open loop · p | For a numerical optimizer, test the 400 collision configurations on its equally spaced time mesh, including both endpoints. For every other output, test the original discrete path or trajectory poses. Divide the number of poses in contact by the number checked. Extra interpolation points do not enter this count. |
| Tracking reference | The controller follows a submitted trajectory on its native time grid. A path receives a bounded speed profile with stops for reversals and stationary steering when required. These timestamps guide the controller. |
| Execution time T | Measure elapsed **simulation** time through the full reference. If the car is still moving, hold the final pose at zero target speed and keep tracking until the first control update with speed magnitude at most 0.01 m/s. Include the hold in contact, effort and tracking calculations. |
| Closed loop · q | A common nonlinear model predictive controller tracks the reference at 0.1 s intervals with a 20-step horizon. A bounded bicycle model advances at steps of at most 1 ms. Divide the number of executed frames in contact by all integrated frames, including the first and last. |
| Contact | The [separating-axis test](scoring/scene_geometry.py) checks each vehicle rectangle against the obstacle polygons. Touching counts as contact. A sample touching two obstacles counts once. Both p and q lie between zero and one. |

Only the submitted configurations enter the open-loop check. The execution check covers the entire simulated motion.

### Timing a path

A geometric path can start on a curved arc. The vehicle starts with straight wheels and takes time to steer before moving. A reversal requires rest. For the shared [hybrid A* search seed](+cp/GearRunTiming.m), the signed circular primitives determine position, heading and curvature on the same arc. Steering equals atan(2.8 × curvature) during motion and can jump at arc joins. The 400 equally spaced warm-start samples include the reversals. These inputs are internal guesses.

HA&#42;+CG refines the path by conjugate gradients. The [curvature reconstruction](planners/HA_CG/+hacg/ContinuousPath.m) filters curvature within each direction of travel, matches each segment's end pose and integrates the new geometry. The [speed profile](planners/HA_CG/+hacg/Profile.m) respects acceleration, braking and steering rates. Time is reserved for steering at departure and at reversals when needed. [Independent integration](scoring/check_cg.py) checks the released controls at two resolutions. TEB and LIOM use the same finite-rate conversion internally on search arcs without running the CG solver. HyperplaneOCP and SE2_NMPC also [reserve time to straighten the front wheels](+cp/RateBoundedSeed.m) at rest, as required by their own terminal constraints. Each conversion runs inside the corresponding solver clock.

### Cost of an accepted plan

**J = 100T + Smooth + Closed + Final XY + Final yaw + Track**. Open-loop checks decide eligibility. All six costs use the simulated execution, with position in metres and angles in radians. Planning time appears separately.

| Column | Contribution to J | Measurement |
|---|---|---|
| 100T | 100 × T | Elapsed closed-loop simulation time to rest, in seconds. |
| Smooth | 1 × ∫(a² + v²ω²) dt + 1 × ∫φ² dt + 5 × N | All terms use **closed-loop** motion. The symbols denote acceleration a, speed v, steering rate ω and steering angle φ. N counts sign changes after excluding speeds below 0.01 m/s in magnitude. |
| Open | Eligibility check | Contact at any submitted pose excludes the plan. |
| Closed | C = 10,000 × 𝟙(q > 0) + 1,000 × q | Any executed contact incurs the step once. Additional frames increase the proportional term. |
| Final XY | 10,000 × (abs(Δx) + abs(Δy)) | Final coordinate errors relative to the task goal, evaluated at rest. |
| Final yaw | 10,000 × abs(wrap(Δθ)) | Shortest final heading error relative to the task goal. |
| Track | 10,000 × (A + G) × (1 + 10,000 r²) | Discrepancy between planned and executed motion over the full horizon. |

**Tracking.** A sums the absolute triangle areas between corresponding path segments, so deviations on opposite sides cannot cancel. G is the time mean of squared position error plus (2.8 × wrapped heading error in radians)². Project the final executed pose onto the reference using that same pose distance. The last closest sample gives r, the fraction of planned distance still remaining. An early stop can therefore increase the tracking cost even on a straight path.

**Examples.** One percent of executed frames in contact adds 10,010 points. A final offset of 1 mm in one coordinate adds 10 points. A heading error of 0.001 rad adds 10 points. The final pose has no tolerance band or pass/fail test.

**Reference and loss.** Only trials with zero contact in both checks can set the case reference R. Loss (%) = 100 × [max(0, J − C − R) + C] / R. The full charge C remains in the loss even if travel is fast. A finite charge cannot enforce a strict ordering of every pair of runs with arbitrarily large pose or tracking errors.

### Timing and repeatability

**Planning.** Each attempt records **planning_s = seed_search_s + guidance_s + solver_stage_s**. The 100 s limit applies to the solver stage. An anytime solver targets the earlier of 100 s or twice the first-solution time. A solver overrun counts as unsuccessful and its measured time remains in the mean. Generic training, compilation, worker startup, policy loading, simulation and scoring are outside this clock. HJBA uses up to eight workers. HOPE runs inference on the CPU.

The [timing inventory](protocol/timing.json) covers all 43 planners. The 22 search-dependent methods pay for a complete search and its swept-body certificate. HJBA pays for the reachable set and safe candidates computed from each map and its start and goal. A measured input is charged once on each use, including repeated trials and unsuccessful calls. No cost is divided by the number of trials. Task-specific work done inside the timed solver is already included. The [case records](protocol/shared_search.json) give the input costs in seconds.

|Case|HA&#42; search|Swept check|Search + check|HJBA guidance|
|:---:|---:|---:|---:|---:|
|01|1.06099|0.02703|1.08802|51.10128|
|02|14.85246|0.00587|14.85833|51.54611|
|03|0.15171|0.00359|0.15529|53.70228|
|04|0.08897|0.00191|0.09087|49.59153|
|05|0.52063|0.00515|0.52578|48.92558|
|06|6.60576|0.00224|6.60799|51.41701|
|07|0.05535|0.00164|0.05700|49.43951|
|08|0.36286|0.00210|0.36496|56.94461|
|09|23.04441|0.00201|23.04642|49.31955|
|10|15.76448|0.00231|15.76679|50.35756|
|11|0.71940|0.00284|0.72224|55.51995|
|12|12.12909|0.00331|12.13240|53.93116|

For example, the shared search for [case 09](#case-09) takes 23.046 s. Each dependent attempt carries that time once, even if its own solver finishes immediately. The combined planning time can exceed 100 s.

**Run conditions.** The 22 search-dependent methods, NeuralFieldParking and HOPE were rerun. NeuralFieldParking builds its topology on the solver clock. HOPE times the map, reset, inference and conversion. For 19 unchanged planners the release uses stored native outputs and elapsed times, with the full HJBA guidance cost assigned to each call. Recorded controls allow closed-loop replay. Planning was batched on one workstation, in groups of up to six single-threaded MATLAB processes for the main deterministic batch. The two bounded-initialization solvers ran in a separate two-process batch that overlapped parts of the main batch. CPU contention and numerical libraries affect wall times. The timings describe these runs on the test host.

**Execution.** Each valid result has an **execution_s** measured from the first to the last integrated vehicle state. **terminal_hold_s** identifies the part spent settling after the reference ends. **final_speed_mps** records the signed speed at completion. Only execution contributes to the duration term in the cost. The two time columns are reported independently.

The seed is `261210000 + 100 × case_id + trial`, with indices starting at one. Some repeats coincide when a random refinement stage is never reached. Each implementation uses the same [settings](protocol/selected_settings.json) across all cases. These settings were adapted on the twelve cases. The figures and scores describe this benchmark and the recorded implementations.

[Scoring code](scoring/local_tracking.py) · [Tracker weights](scoring/tracker_settings.json) · [Reference construction](evaluation/+cpe/MakeReference.m) · [Aggregation code](scoring/aggregate.py) · [Protocol details](scoring/README.md)

## Results by case

Each table covers all 43 planners. **Solved** counts valid runs. **Plan s** averages elapsed planning seconds across every run. **Execution s** averages simulated time to rest for valid runs. The six cost columns, **Cost** and **Loss %** average valid runs only. **Open rejects** counts trials rejected for submitted contact. **Contact runs** counts admitted trials with at least one executed contact. **Contact cost** averages the full contact charge across admitted trials. A dash means no valid result. A reported zero is measured. A small nonzero number may use scientific notation.

Each reference below is an individual trial. A stochastic method can supply the lowest-cost trial while its average loss remains positive. The comparison uses full precision before rounding. The [workbook](results/CommonParking.xlsx?raw=true) includes the individual trials below each case table.

The footprints and signed speeds use **HA&#42;+CG, trial 1** throughout. The path length follows the submitted rear-axle polyline. The blue profile is the timed reference and the dashed orange profile is the simulated response.

[01](#case-01) · [02](#case-02) · [03](#case-03) · [04](#case-04) · [05](#case-05) · [06](#case-06) · [07](#case-07) · [08](#case-08) · [09](#case-09) · [10](#case-10) · [11](#case-11) · [12](#case-12)

### Case 01

**Parallel · open slot.** Two parked cars and a curb define a nominal 7.0 m parallel slot. The vehicle starts oblique to the curb.

![Case 01. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-01.png)

**Best contact-free cost 1,110.671** · SE2_NMPC, trial 1.

|Planner|Solved|Success|Plan s|Execution s|100T|Smooth|Open rejects|Contact runs|Contact cost|Final XY|Final yaw|Track|Cost|Loss %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BiRRT_HC|30/30|100.0%|0.064|32.477|3,247.718|53.951|0|0|0|10.238|1.943|11.670|3,325.520|199.42|
|BiRRT_HCR|30/30|100.0%|0.137|36.834|3,683.357|48.794|0|0|0|6.898|0.162|4.586|3,743.797|237.08|
|CC_PRM|30/30|100.0%|0.229|39.963|3,996.307|49.481|0|0|0|5.981|0.228|2.890|4,054.887|265.08|
|LamirauxSmooth|30/30|100.0%|4.979|87.909|8,790.863|163.162|0|0|0|8.958|0.108|13.562|8,976.653|708.22|
|LaumondRS|30/30|100.0%|1.165|41.632|4,163.194|38.252|0|0|0|11.713|2.692|0.968|4,216.819|279.66|
|RTR_TTS|26/30|86.7%|2.697|133.279|13,327.911|145.667|0|0|0|8.261|0.113|2,937.328|16,419.280|1,378.32|
|Sinusoid_RTR|19/30|63.3%|2.863|99.324|9,932.386|201.379|0|0|0|5.641|1.331|56.735|10,197.472|818.14|
|BIAGT|1/1|100.0%|2.305|32.717|3,271.740|39.869|0|0|0|4.310|1.303|1.382|3,318.604|198.79|
|BicchiTangents|0/1|0.0%|0.193|—|—|—|0|—|—|—|—|—|—|—|
|BL_Dijkstra|1/1|100.0%|33.136|87.510|8,751.043|69.953|0|0|0|500.626|99.013|6.908|9,427.544|748.82|
|CPRM|30/30|100.0%|17.764|37.422|3,742.214|42.045|0|0|0|103.704|119.653|497.050|4,504.665|305.58|
|DPGrid|1/1|100.0%|30.403|19.322|1,932.155|25.980|0|0|0|8.999|14.166|91.723|2,073.023|86.65|
|GraphBellman|0/1|0.0%|23.522|—|—|—|0|—|—|—|—|—|—|—|
|HA&#42;+CG|1/1|100.0%|2.594|23.025|2,302.468|27.138|0|0|0|8.724|1.664|0.809|2,340.803|110.76|
|HJBA|30/30|100.0%|51.454|29.904|2,990.430|36.239|0|0|0|7.504|1.228|1.718|3,037.119|173.45|
|OSEHS|1/1|100.0%|17.521|25.709|2,570.943|31.108|0|0|0|0.195|0.021|1.388|2,603.655|134.42|
|RRTStarConnect|30/30|100.0%|0.048|30.925|3,092.505|40.588|0|0|0|8.550|1.898|2.154|3,145.695|183.22|
|SmoothBiRRT|29/30|96.7%|14.262|42.188|4,218.819|58.543|0|0|0|7.059|1.397|8.017|4,293.836|286.60|
|TEB|30/30|100.0%|19.141|22.753|2,275.302|26.536|0|0|0|14.214|2.811|4.971|2,323.834|109.23|
|WGRRT|30/30|100.0%|0.247|54.532|5,453.197|72.149|0|0|0|7.669|1.765|2.344|5,537.124|398.54|
|AnytimePSRO|1/1|100.0%|10.971|11.436|1,143.581|24.456|0|0|0|23.930|30.881|224.537|1,447.387|30.32|
|BOMP|1/1|100.0%|9.907|21.797|2,179.728|18.409|0|1|10,001.873|0.575|0.015|53.232|12,253.831|1,003.28|
|DFTPAV_Path|0/1|0.0%|3.997|—|—|—|0|—|—|—|—|—|—|—|
|DL_IAPS_PJSO|1/1|100.0%|3.343|43.178|4,317.809|21.249|0|0|0|0.443|0.093|1.637|4,341.231|290.87|
|Eta3|1/1|100.0%|16.156|17.214|1,721.400|24.352|0|0|0|1.825|0.401|2.029|1,750.007|57.56|
|H_OBCA|1/1|100.0%|16.739|12.897|1,289.685|19.495|0|1|10,001.158|0.173|0.375|1.534|11,312.421|918.52|
|HyperplaneOCP|1/1|100.0%|21.999|10.761|1,076.083|24.505|0|0|0|10.201|4.542|7.606|1,122.936|1.10|
|IndirectOCP|1/1|100.0%|12.951|10.990|1,098.992|25.575|0|0|0|0.964|0.049|2.521|1,128.100|1.57|
|KinoDeform|29/30|96.7%|3.979|32.391|3,239.082|57.837|0|0|0|2.271|0.146|1.776|3,301.114|197.22|
|LIOM|1/1|100.0%|63.972|22.610|2,260.969|25.751|0|0|0|17.190|6.541|89.998|2,400.449|116.13|
|PointPotentialOCP|1/1|100.0%|8.807|10.662|1,066.155|26.405|0|0|0|8.817|0.412|28.036|1,129.825|1.72|
|RITP|1/1|100.0%|1.450|46.584|4,658.443|23.238|0|0|0|0.052|0.101|0.241|4,682.074|321.55|
|SE2_NMPC|1/1|100.0%|38.789|10.657|1,065.675|26.364|0|0|0|8.286|0.384|9.963|1,110.671|0|
|SLiFS|1/1|100.0%|11.990|26.627|2,662.735|24.943|0|0|0|6.587|0.545|100.770|2,795.580|151.70|
|STC|1/1|100.0%|5.975|11.479|1,147.874|26.398|0|0|0|105.836|113.750|595.342|1,989.200|79.10|
|TDR_OBCA|1/1|100.0%|20.071|17.463|1,746.292|27.595|0|0|0|24.589|117.113|552.390|2,467.980|122.21|
|TPCKC|1/1|100.0%|34.942|10.722|1,072.153|26.093|0|0|0|99.576|3.889|377.322|1,579.032|42.17|
|TriangleArea|1/1|100.0%|10.132|11.378|1,137.797|26.644|0|0|0|38.579|26.115|159.220|1,388.354|25.00|
|VPF|1/1|100.0%|18.055|12.489|1,248.878|21.508|0|0|0|30.423|10.371|63.706|1,374.886|23.79|
|GuidanceRules|0/1|0.0%|0.221|—|—|—|1|—|—|—|—|—|—|—|
|FeedbackParking|1/1|100.0%|4.201|42.648|4,264.792|52.943|0|0|0|32.409|20.552|375.406|4,746.102|327.32|
|NeuralFieldParking|1/1|100.0%|7.840|25.765|2,576.464|31.141|0|0|0|15.407|3.529|0.996|2,627.537|136.57|
|HOPE|30/30|100.0%|0.829|35.709|3,570.925|49.544|0|0|0|21.274|4.690|1.223|3,647.656|228.42|

[Case data](cases/Case01.mat) · [Plot data](figures/data/HA_CG_01_01.npz) · [Cost key](#cost-of-an-accepted-plan) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-02)

### Case 02

**Parallel · compact slot.** The start and goal match the first task. Shortening the nominal slot to 5.9 m reduces the space available for swinging the front end.

![Case 02. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-02.png)

**Best contact-free cost 1,352.807** · HyperplaneOCP, trial 1.

|Planner|Solved|Success|Plan s|Execution s|100T|Smooth|Open rejects|Contact runs|Contact cost|Final XY|Final yaw|Track|Cost|Loss %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BiRRT_HC|30/30|100.0%|5.632|47.626|4,762.639|85.409|0|1|333.335|8.838|1.857|10.727|5,202.805|284.59|
|BiRRT_HCR|10/30|33.3%|81.756|63.665|6,366.477|96.566|0|0|0|8.341|0.080|7.139|6,478.604|378.90|
|CC_PRM|30/30|100.0%|15.257|91.868|9,186.808|171.103|0|0|0|7.675|0.182|4.594|9,370.363|592.66|
|LamirauxSmooth|30/30|100.0%|20.548|243.557|24,355.694|492.513|0|0|0|11.194|0.781|35.098|24,895.281|1,740.27|
|LaumondRS|30/30|100.0%|14.982|36.060|3,605.953|41.909|0|0|0|14.047|3.249|1.209|3,666.366|171.02|
|RTR_TTS|24/30|80.0%|2.918|324.522|32,452.220|247.117|0|1|416.724|9.028|0.352|4,308.013|37,433.453|2,667.10|
|Sinusoid_RTR|13/30|43.3%|4.442|166.732|16,673.183|503.157|0|0|0|12.977|0.673|240.894|17,430.886|1,188.50|
|BIAGT|1/1|100.0%|1.487|56.908|5,690.789|76.361|0|0|0|2.043|0.230|1.530|5,770.953|326.59|
|BicchiTangents|0/1|0.0%|0.159|—|—|—|0|—|—|—|—|—|—|—|
|BL_Dijkstra|0/1|0.0%|33.815|—|—|—|0|—|—|—|—|—|—|—|
|CPRM|22/30|73.3%|17.321|55.311|5,531.097|59.336|0|0|0|40.446|81.593|187.255|5,899.728|336.11|
|DPGrid|0/1|0.0%|1.066|—|—|—|0|—|—|—|—|—|—|—|
|GraphBellman|0/1|0.0%|23.111|—|—|—|0|—|—|—|—|—|—|—|
|HA&#42;+CG|1/1|100.0%|15.257|26.281|2,628.130|34.775|0|0|0|10.517|2.087|1.583|2,677.091|97.89|
|HJBA|30/30|100.0%|51.854|37.603|3,760.252|44.543|0|0|0|9.890|2.352|1.826|3,818.863|182.29|
|OSEHS|1/1|100.0%|18.644|35.646|3,564.557|36.314|0|0|0|13.487|3.186|1.189|3,618.733|167.50|
|RRTStarConnect|30/30|100.0%|3.547|38.819|3,881.915|49.003|0|0|0|7.349|1.655|2.084|3,942.006|191.39|
|SmoothBiRRT|0/30|0.0%|97.038|—|—|—|0|—|—|—|—|—|—|—|
|TEB|30/30|100.0%|33.587|25.869|2,586.943|33.671|0|0|0|11.607|2.191|7.424|2,641.836|95.29|
|WGRRT|27/30|90.0%|1.906|51.393|5,139.306|69.160|0|0|0|8.098|1.921|2.062|5,220.547|285.90|
|AnytimePSRO|1/1|100.0%|25.966|16.014|1,601.383|25.294|0|0|0|22.302|48.730|149.841|1,847.549|36.57|
|BOMP|1/1|100.0%|30.518|17.779|1,777.883|23.718|0|1|10,001.457|8.322|1.225|122.534|11,935.139|782.25|
|DFTPAV_Path|1/1|100.0%|19.929|21.659|2,165.925|31.114|0|0|0|0.208|0.131|3.551|2,200.928|62.69|
|DL_IAPS_PJSO|1/1|100.0%|28.888|51.525|5,152.472|28.083|0|0|0|0.628|0.106|2.606|5,183.895|283.20|
|Eta3|1/1|100.0%|84.560|21.014|2,101.372|30.749|0|0|0|1.777|0.602|1.874|2,136.374|57.92|
|H_OBCA|1/1|100.0%|35.238|15.821|1,582.081|18.345|0|1|10,001.386|0.759|1.185|2.078|11,605.833|757.91|
|HyperplaneOCP|1/1|100.0%|33.661|13.100|1,309.983|29.256|0|0|0|4.023|4.907|4.638|1,352.807|0|
|IndirectOCP|0/1|0.0%|45.207|—|—|—|0|—|—|—|—|—|—|—|
|KinoDeform|15/30|50.0%|34.387|38.799|3,879.940|78.329|0|0|0|3.066|0.198|1.835|3,963.367|192.97|
|LIOM|0/1|0.0%|112.629|—|—|—|0|—|—|—|—|—|—|—|
|PointPotentialOCP|1/1|100.0%|20.331|16.608|1,660.778|31.431|0|1|10,001.680|2.857|6.567|1.441|11,704.754|765.22|
|RITP|1/1|100.0%|14.925|45.557|4,555.678|28.198|0|0|0|0.038|0.151|0.451|4,584.515|238.89|
|SE2_NMPC|0/1|0.0%|106.161|—|—|—|0|—|—|—|—|—|—|—|
|SLiFS|1/1|100.0%|26.725|26.671|2,667.110|36.406|0|0|0|18.886|2.525|120.019|2,844.947|110.30|
|STC|1/1|100.0%|17.417|19.038|1,903.785|61.537|0|0|0|57.658|48.651|144.545|2,216.176|63.82|
|TDR_OBCA|1/1|100.0%|40.130|22.169|2,216.906|28.067|0|1|10,062.253|17.878|83.660|359.419|12,768.182|843.83|
|TPCKC|0/1|0.0%|114.631|—|—|—|0|—|—|—|—|—|—|—|
|TriangleArea|1/1|100.0%|27.652|16.110|1,610.995|28.741|0|0|0|14.891|36.015|132.745|1,823.388|34.79|
|VPF|1/1|100.0%|73.764|17.396|1,739.550|26.651|0|0|0|2.253|0.681|13.130|1,782.266|31.75|
|GuidanceRules|0/1|0.0%|0.023|—|—|—|1|—|—|—|—|—|—|—|
|FeedbackParking|1/1|100.0%|3.774|43.075|4,307.497|52.165|0|0|0|24.172|45.542|338.179|4,767.554|252.42|
|NeuralFieldParking|1/1|100.0%|12.774|55.479|5,547.900|92.346|0|0|0|10.252|2.465|1.241|5,654.203|317.96|
|HOPE|30/30|100.0%|1.856|77.147|7,714.716|152.104|0|0|0|57.860|18.492|1.977|7,945.150|487.31|

[Case data](cases/Case02.mat) · [Plot data](figures/data/HA_CG_02_01.npz) · [Cost key](#cost-of-an-accepted-plan) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-03)

### Case 03

**Perpendicular · skewed neighbors.** The two neighboring vehicles are skewed relative to the bay. The rear wall limits how far the vehicle can back in while straightening.

![Case 03. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-03.png)

**Best contact-free cost 989.804** · IndirectOCP, trial 1.

|Planner|Solved|Success|Plan s|Execution s|100T|Smooth|Open rejects|Contact runs|Contact cost|Final XY|Final yaw|Track|Cost|Loss %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BiRRT_HC|30/30|100.0%|0.015|28.152|2,815.229|47.764|0|0|0|8.833|1.906|10.509|2,884.241|191.40|
|BiRRT_HCR|30/30|100.0%|0.051|33.998|3,399.761|44.348|0|0|0|7.899|0.122|3.496|3,455.625|249.12|
|CC_PRM|30/30|100.0%|0.068|27.967|2,796.711|32.746|0|0|0|6.882|0.195|2.398|2,838.932|186.82|
|LamirauxSmooth|30/30|100.0%|0.882|66.464|6,646.379|126.601|0|0|0|11.526|0.022|12.938|6,797.467|586.75|
|LaumondRS|30/30|100.0%|0.283|32.092|3,209.184|28.830|0|0|0|2.129|0.400|1.831|3,242.376|227.58|
|RTR_TTS|30/30|100.0%|0.016|15.717|1,571.676|23.342|0|0|0|34.518|0.017|26.214|1,655.768|67.28|
|Sinusoid_RTR|30/30|100.0%|0.596|49.723|4,972.284|69.334|0|0|0|13.736|0.003|17.624|5,072.981|412.52|
|BIAGT|1/1|100.0%|0.033|34.988|3,498.766|40.877|0|0|0|5.975|1.277|1.223|3,548.117|258.47|
|BicchiTangents|1/1|100.0%|0.172|15.153|1,515.299|17.805|0|0|0|8.463|1.581|2.366|1,545.516|56.14|
|BL_Dijkstra|1/1|100.0%|10.423|121.146|12,114.614|89.739|0|0|0|533.867|103.469|14.580|12,856.269|1,198.87|
|CPRM|30/30|100.0%|10.231|45.134|4,513.368|47.904|0|0|0|17.847|11.335|131.514|4,721.969|377.06|
|DPGrid|1/1|100.0%|2.678|16.378|1,637.777|19.062|0|0|0|15.703|0.071|62.148|1,734.762|75.26|
|GraphBellman|0/1|0.0%|18.277|—|—|—|0|—|—|—|—|—|—|—|
|HA&#42;+CG|1/1|100.0%|0.397|19.478|1,947.784|20.457|0|0|0|13.792|2.502|2.410|1,986.945|100.74|
|HJBA|30/30|100.0%|53.889|26.257|2,625.695|31.817|0|0|0|6.764|1.478|2.956|2,668.710|169.62|
|OSEHS|0/1|0.0%|97.031|—|—|—|0|—|—|—|—|—|—|—|
|RRTStarConnect|30/30|100.0%|0.017|25.698|2,569.820|28.092|0|0|0|8.645|1.741|2.120|2,610.419|163.73|
|SmoothBiRRT|29/30|96.7%|9.732|40.863|4,086.310|50.504|0|0|0|8.377|1.699|6.233|4,153.123|319.59|
|TEB|30/30|100.0%|23.047|19.291|1,929.116|20.083|0|0|0|4.184|0.794|4.946|1,959.123|97.93|
|WGRRT|30/30|100.0%|2.207|43.386|4,338.628|49.744|0|0|0|8.362|1.772|2.164|4,400.671|344.60|
|AnytimePSRO|1/1|100.0%|4.540|9.690|969.030|18.542|0|0|0|9.091|7.327|75.884|1,079.874|9.10|
|BOMP|1/1|100.0%|4.796|14.292|1,429.190|12.224|0|0|0|1.353|0.188|18.501|1,461.455|47.65|
|DFTPAV_Path|0/1|0.0%|9.893|—|—|—|0|—|—|—|—|—|—|—|
|DL_IAPS_PJSO|1/1|100.0%|2.818|35.824|3,582.425|12.360|0|0|0|0.134|0.393|1.069|3,596.382|263.34|
|Eta3|1/1|100.0%|22.653|12.001|1,200.064|17.600|0|0|0|0.882|0.125|10.406|1,229.077|24.17|
|H_OBCA|1/1|100.0%|2.800|11.499|1,149.855|13.710|0|0|0|0.126|0.107|1.479|1,165.277|17.73|
|HyperplaneOCP|1/1|100.0%|6.466|9.658|965.799|18.482|0|0|0|18.084|2.352|34.082|1,038.798|4.95|
|IndirectOCP|1/1|100.0%|7.761|9.698|969.820|18.235|0|0|0|0.259|0.018|1.471|989.804|0|
|KinoDeform|30/30|100.0%|1.376|24.947|2,494.697|33.560|0|0|0|2.860|0.146|1.520|2,532.783|155.89|
|LIOM|1/1|100.0%|70.348|19.495|1,949.538|29.671|0|0|0|24.443|14.402|72.507|2,090.561|111.21|
|PointPotentialOCP|1/1|100.0%|3.806|9.508|950.832|19.302|0|0|0|36.894|5.476|41.983|1,054.487|6.53|
|RITP|1/1|100.0%|0.468|36.739|3,673.858|15.795|0|0|0|0.015|0.027|0.304|3,690.000|272.80|
|SE2_NMPC|1/1|100.0%|2.561|9.508|950.812|19.302|0|0|0|36.975|5.894|53.425|1,066.408|7.74|
|SLiFS|1/1|100.0%|11.705|18.848|1,884.824|14.451|0|0|0|8.713|2.730|71.336|1,982.053|100.25|
|STC|1/1|100.0%|14.410|95.547|9,554.680|134.764|0|0|0|305.265|24.309|44,226.082|54,245.100|5,380.39|
|TDR_OBCA|1/1|100.0%|9.855|14.382|1,438.154|18.307|0|0|0|1.638|0.973|71.368|1,530.440|54.62|
|TPCKC|1/1|100.0%|5.995|9.521|952.118|19.318|0|0|0|186.610|27.031|563.470|1,748.548|76.66|
|TriangleArea|1/1|100.0%|13.018|9.728|972.836|24.309|0|0|0|29.288|0.753|161.881|1,189.067|20.13|
|VPF|1/1|100.0%|16.537|22.859|2,285.932|14.340|0|0|0|13.758|4.679|13.228|2,331.937|135.60|
|GuidanceRules|0/1|0.0%|0.004|—|—|—|0|—|—|—|—|—|—|—|
|FeedbackParking|1/1|100.0%|4.359|46.167|4,616.679|60.590|0|0|0|14.074|3.188|3,171.750|7,866.281|694.73|
|NeuralFieldParking|1/1|100.0%|3.832|33.581|3,358.136|41.250|0|0|0|12.046|2.599|0.569|3,414.600|244.98|
|HOPE|30/30|100.0%|0.951|19.942|1,994.170|28.563|0|0|0|37.897|3.572|2.857|2,067.059|108.84|

[Case data](cases/Case03.mat) · [Plot data](figures/data/HA_CG_03_01.npz) · [Cost key](#cost-of-an-accepted-plan) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-04)

### Case 04

**Angled · asymmetric mouth.** Two curbs bound an angled approach. The neighboring cars leave unequal clearance on the two sides of the entrance.

![Case 04. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-04.png)

**Best contact-free cost 1,043.630** · IndirectOCP, trial 1.

|Planner|Solved|Success|Plan s|Execution s|100T|Smooth|Open rejects|Contact runs|Contact cost|Final XY|Final yaw|Track|Cost|Loss %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BiRRT_HC|30/30|100.0%|0.021|31.382|3,138.219|53.112|0|0|0|9.462|2.296|9.199|3,212.288|207.80|
|BiRRT_HCR|30/30|100.0%|0.098|42.613|4,261.269|50.736|0|0|0|6.405|0.093|3.772|4,322.275|314.16|
|CC_PRM|30/30|100.0%|0.143|36.926|3,692.626|41.744|0|0|0|5.044|0.162|3.045|3,742.621|258.62|
|LamirauxSmooth|30/30|100.0%|1.843|120.207|12,020.723|238.709|0|0|0|11.245|0.183|13.384|12,284.243|1,077.07|
|LaumondRS|30/30|100.0%|0.168|24.443|2,444.253|26.269|0|0|0|12.722|3.121|1.879|2,488.244|138.42|
|RTR_TTS|30/30|100.0%|0.034|14.339|1,433.902|18.587|0|0|0|14.384|0.114|66.454|1,533.442|46.93|
|Sinusoid_RTR|30/30|100.0%|0.861|48.356|4,835.562|67.219|0|0|0|22.853|0.012|18.253|4,943.899|373.72|
|BIAGT|1/1|100.0%|0.083|50.613|5,061.251|59.820|0|0|0|8.316|1.898|1.776|5,133.061|391.85|
|BicchiTangents|1/1|100.0%|0.167|21.911|2,191.075|24.567|0|0|0|7.576|1.605|2.820|2,227.642|113.45|
|BL_Dijkstra|1/1|100.0%|8.753|97.375|9,737.469|78.037|0|0|0|196.145|16.396|13.017|10,041.063|862.13|
|CPRM|30/30|100.0%|9.909|44.673|4,467.345|49.250|0|2|671.874|24.379|64.300|454.308|5,731.456|449.18|
|DPGrid|1/1|100.0%|4.696|17.043|1,704.340|19.313|0|0|0|13.791|4.733|112.343|1,854.520|77.70|
|GraphBellman|0/1|0.0%|40.567|—|—|—|0|—|—|—|—|—|—|—|
|HA&#42;+CG|1/1|100.0%|0.278|19.819|1,981.873|21.366|0|0|0|9.269|1.730|5.251|2,019.490|93.51|
|HJBA|30/30|100.0%|49.770|27.469|2,746.917|29.545|0|0|0|9.785|2.189|2.375|2,790.811|167.41|
|OSEHS|1/1|100.0%|5.110|23.685|2,368.454|26.207|0|0|0|10.387|2.219|2.514|2,409.782|130.90|
|RRTStarConnect|30/30|100.0%|0.029|37.317|3,731.734|42.762|0|0|0|7.903|1.833|4.099|3,788.331|263.00|
|SmoothBiRRT|29/30|96.7%|21.305|54.386|5,438.563|64.180|0|0|0|7.440|1.830|8.682|5,520.695|428.99|
|TEB|30/30|100.0%|24.146|19.707|1,970.709|21.273|0|0|0|0.643|0.179|6.226|1,999.031|91.55|
|WGRRT|30/30|100.0%|2.085|58.476|5,847.650|74.549|0|0|0|7.932|1.890|2.812|5,934.833|468.67|
|AnytimePSRO|1/1|100.0%|6.889|10.289|1,028.853|19.808|0|0|0|9.433|8.443|115.430|1,181.967|13.26|
|BOMP|1/1|100.0%|11.041|15.112|1,511.224|12.262|0|0|0|2.021|0.460|16.217|1,542.184|47.77|
|DFTPAV_Path|1/1|100.0%|2.466|14.850|1,485.026|18.229|0|0|0|10.676|0.002|1.684|1,515.616|45.23|
|DL_IAPS_PJSO|1/1|100.0%|8.596|36.203|3,620.341|14.021|0|0|0|0.203|0.751|1.361|3,636.678|248.46|
|Eta3|1/1|100.0%|33.899|15.094|1,509.365|18.651|0|0|0|0.658|0.101|1.524|1,530.299|46.63|
|H_OBCA|1/1|100.0%|3.514|12.129|1,212.902|14.222|0|0|0|7.268|0.140|1.580|1,236.111|18.44|
|HyperplaneOCP|1/1|100.0%|6.103|10.267|1,026.661|19.814|0|0|0|15.348|2.431|33.764|1,098.018|5.21|
|IndirectOCP|1/1|100.0%|11.054|10.204|1,020.361|20.186|0|0|0|0.937|0.379|1.767|1,043.630|0|
|KinoDeform|30/30|100.0%|2.199|27.468|2,746.840|32.211|0|0|0|3.978|0.109|1.978|2,785.116|166.87|
|LIOM|1/1|100.0%|77.386|19.133|1,913.304|19.861|0|0|0|23.629|16.785|87.874|2,061.453|97.53|
|PointPotentialOCP|0/1|0.0%|93.535|—|—|—|0|—|—|—|—|—|—|—|
|RITP|1/1|100.0%|0.218|43.766|4,376.644|18.667|0|0|0|0.005|0.008|0.255|4,395.579|321.18|
|SE2_NMPC|1/1|100.0%|12.677|10.094|1,009.424|21.150|0|0|0|43.195|10.624|75.774|1,160.167|11.17|
|SLiFS|1/1|100.0%|9.068|26.659|2,665.866|8.563|0|0|0|15.560|8.090|86.233|2,784.312|166.79|
|STC|1/1|100.0%|3.483|10.349|1,034.929|26.136|0|0|0|9.276|8.541|113.655|1,192.537|14.27|
|TDR_OBCA|1/1|100.0%|7.623|14.619|1,461.899|21.344|0|1|10,000.954|5.126|2.757|166.089|11,658.168|1,017.08|
|TPCKC|1/1|100.0%|69.648|10.120|1,012.031|20.882|0|0|0|108.221|35.896|298.292|1,475.323|41.36|
|TriangleArea|1/1|100.0%|18.838|10.191|1,019.114|21.102|0|0|0|26.914|2.226|128.017|1,197.373|14.73|
|VPF|1/1|100.0%|2.445|10.714|1,071.429|17.039|0|0|0|33.700|18.468|62.055|1,202.691|15.24|
|GuidanceRules|1/1|100.0%|0.011|16.597|1,659.732|20.408|0|0|0|4.058|0.736|8.682|1,693.616|62.28|
|FeedbackParking|1/1|100.0%|6.000|84.830|8,483.048|133.100|0|0|0|9.236|2.141|787.790|9,415.316|802.17|
|NeuralFieldParking|1/1|100.0%|6.170|38.718|3,871.779|44.990|0|0|0|7.751|1.901|1.617|3,928.038|276.38|
|HOPE|29/30|96.7%|4.390|43.447|4,344.694|60.632|0|0|0|10.698|2.488|4.060|4,422.572|323.77|

[Case data](cases/Case04.mat) · [Plot data](figures/data/HA_CG_04_01.npz) · [Cost key](#cost-of-an-accepted-plan) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-05)

### Case 05

**Irregular · four-car pocket.** Four parked vehicles form an irregular pocket. The planner must find a way into the opening while reserving room to align the body.

![Case 05. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-05.png)

**Best contact-free cost 988.286** · IndirectOCP, trial 1.

|Planner|Solved|Success|Plan s|Execution s|100T|Smooth|Open rejects|Contact runs|Contact cost|Final XY|Final yaw|Track|Cost|Loss %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BiRRT_HC|30/30|100.0%|0.020|27.194|2,719.411|42.751|0|0|0|9.487|2.014|8.664|2,782.328|181.53|
|BiRRT_HCR|30/30|100.0%|0.076|38.025|3,802.460|47.947|0|0|0|7.915|0.035|4.042|3,862.399|290.82|
|CC_PRM|30/30|100.0%|0.326|39.349|3,934.862|49.810|0|0|0|6.866|0.156|2.784|3,994.478|304.18|
|LamirauxSmooth|30/30|100.0%|1.665|99.568|9,956.787|193.202|0|0|0|12.764|0.074|13.445|10,176.272|929.69|
|LaumondRS|30/30|100.0%|0.620|32.335|3,233.543|30.167|0|0|0|15.837|3.463|0.972|3,283.982|232.29|
|RTR_TTS|27/30|90.0%|2.102|234.864|23,486.425|206.318|0|0|0|10.780|0.110|1,506.591|25,210.225|2,450.90|
|Sinusoid_RTR|8/30|26.7%|5.120|123.987|12,398.736|333.628|0|0|0|4.136|2.170|170.107|12,908.776|1,206.18|
|BIAGT|1/1|100.0%|0.026|47.978|4,797.825|49.287|0|0|0|14.919|3.239|1.247|4,866.517|392.42|
|BicchiTangents|1/1|100.0%|0.171|22.032|2,203.230|33.718|0|0|0|12.353|2.459|0.524|2,252.284|127.90|
|BL_Dijkstra|1/1|100.0%|17.717|32.507|3,250.739|30.619|0|0|0|674.457|141.800|1.813|4,099.427|314.80|
|CPRM|27/30|90.0%|16.392|39.578|3,957.773|37.551|0|0|0|18.761|7.663|211.584|4,233.332|328.35|
|DPGrid|1/1|100.0%|86.435|25.324|2,532.382|24.303|0|0|0|10.476|1.446|61.076|2,629.682|166.09|
|GraphBellman|0/1|0.0%|33.461|—|—|—|0|—|—|—|—|—|—|—|
|HA&#42;+CG|1/1|100.0%|0.820|23.128|2,312.756|21.820|0|0|0|13.956|2.402|3.689|2,354.622|138.25|
|HJBA|30/30|100.0%|49.114|29.461|2,946.088|35.083|0|0|0|11.149|2.426|2.134|2,996.878|203.24|
|OSEHS|1/1|100.0%|0.099|19.751|1,975.144|22.531|0|0|0|16.743|3.672|1.384|2,019.475|104.34|
|RRTStarConnect|30/30|100.0%|0.035|28.742|2,874.229|34.939|0|0|0|10.459|2.255|2.784|2,924.665|195.93|
|SmoothBiRRT|17/30|56.7%|56.871|39.186|3,918.588|45.081|0|0|0|12.863|2.756|5.202|3,984.490|303.17|
|TEB|30/30|100.0%|26.360|22.654|2,265.398|20.878|0|0|0|15.796|2.692|5.423|2,310.187|133.76|
|WGRRT|30/30|100.0%|2.660|50.909|5,090.850|64.297|0|0|0|9.762|2.187|1.812|5,168.908|423.02|
|AnytimePSRO|1/1|100.0%|2.286|10.122|1,012.158|16.069|0|0|0|10.936|6.681|68.693|1,114.537|12.77|
|BOMP|1/1|100.0%|8.398|14.290|1,429.047|11.598|0|0|0|1.460|0.287|22.699|1,465.090|48.25|
|DFTPAV_Path|0/1|0.0%|4.658|—|—|—|0|—|—|—|—|—|—|—|
|DL_IAPS_PJSO|1/1|100.0%|4.777|31.247|3,124.691|12.909|0|0|0|0.570|1.046|1.170|3,140.385|217.76|
|Eta3|1/1|100.0%|12.545|11.250|1,125.044|17.086|0|0|0|12.468|0.055|4.238|1,158.891|17.26|
|H_OBCA|1/1|100.0%|4.961|11.086|1,108.553|13.999|0|0|0|7.866|0.037|1.346|1,131.801|14.52|
|HyperplaneOCP|1/1|100.0%|6.501|9.325|932.512|18.510|0|0|0|17.014|6.807|38.555|1,013.398|2.54|
|IndirectOCP|1/1|100.0%|10.607|9.545|954.476|17.963|0|0|0|11.929|2.387|1.530|988.286|0|
|KinoDeform|29/30|96.7%|4.049|27.590|2,759.035|42.380|0|0|0|3.097|0.121|1.723|2,806.356|183.96|
|LIOM|1/1|100.0%|86.664|22.150|2,214.967|20.855|0|0|0|19.529|19.494|109.909|2,384.755|141.30|
|PointPotentialOCP|1/1|100.0%|9.391|9.194|919.373|19.137|0|0|0|34.580|28.511|123.734|1,125.334|13.87|
|RITP|1/1|100.0%|0.938|24.700|2,470.039|11.728|0|0|0|0.009|0.003|0.724|2,482.503|151.19|
|SE2_NMPC|1/1|100.0%|8.480|9.193|919.350|19.136|0|0|0|38.112|31.269|145.092|1,152.958|16.66|
|SLiFS|1/1|100.0%|11.880|26.656|2,665.560|20.614|0|0|0|28.796|7.585|135.711|2,858.265|189.21|
|STC|1/1|100.0%|5.066|12.588|1,258.763|23.441|0|0|0|20.439|15.061|106.371|1,424.075|44.10|
|TDR_OBCA|1/1|100.0%|3.296|15.688|1,568.766|19.490|0|0|0|15.090|11.749|131.734|1,746.830|76.75|
|TPCKC|1/1|100.0%|5.473|9.202|920.201|19.084|0|0|0|271.440|188.596|1,009.891|2,409.212|143.78|
|TriangleArea|1/1|100.0%|4.972|9.990|999.025|19.798|0|0|0|13.009|9.910|99.595|1,141.336|15.49|
|VPF|1/1|100.0%|5.322|10.261|1,026.109|17.204|0|0|0|14.655|3.106|18.251|1,079.326|9.21|
|GuidanceRules|0/1|0.0%|0.037|—|—|—|1|—|—|—|—|—|—|—|
|FeedbackParking|0/1|0.0%|3.730|—|—|—|0|—|—|—|—|—|—|—|
|NeuralFieldParking|1/1|100.0%|6.480|38.214|3,821.422|34.035|0|0|0|8.016|1.743|0.828|3,866.044|291.19|
|HOPE|30/30|100.0%|0.784|25.013|2,501.258|31.707|0|0|0|17.249|3.763|1.104|2,555.082|158.54|

[Case data](cases/Case05.mat) · [Plot data](figures/data/HA_CG_05_01.npz) · [Cost key](#cost-of-an-accepted-plan) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-06)

### Case 06

**Twin pillars · staggered bay entrance.** Two staggered pillars constrain the entrance between parked cars. The vehicle must clear both pillars before it settles against the back wall.

![Case 06. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-06.png)

**Best contact-free cost 1,090.835** · HyperplaneOCP, trial 1.

|Planner|Solved|Success|Plan s|Execution s|100T|Smooth|Open rejects|Contact runs|Contact cost|Final XY|Final yaw|Track|Cost|Loss %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BiRRT_HC|29/30|96.7%|0.028|35.755|3,575.484|61.171|1|0|0|7.693|1.906|12.250|3,658.505|235.39|
|BiRRT_HCR|30/30|100.0%|0.079|42.098|4,209.832|57.043|0|0|0|9.372|0.181|4.972|4,281.400|292.49|
|CC_PRM|30/30|100.0%|0.137|36.497|3,649.734|45.867|0|0|0|7.308|0.225|3.603|3,706.737|239.81|
|LamirauxSmooth|30/30|100.0%|7.952|107.170|10,717.034|205.949|0|0|0|17.257|0.059|12.786|10,953.085|904.10|
|LaumondRS|30/30|100.0%|6.727|44.793|4,479.350|40.514|0|0|0|1.516|0.170|2.025|4,523.574|314.69|
|RTR_TTS|30/30|100.0%|0.026|17.546|1,754.562|28.884|0|0|0|18.248|3.33e-11|32.498|1,834.191|68.15|
|Sinusoid_RTR|13/30|43.3%|3.979|89.840|8,983.993|137.983|0|0|0|15.101|0.263|33.919|9,171.259|740.76|
|BIAGT|1/1|100.0%|0.447|58.156|5,815.642|54.908|0|0|0|13.519|3.269|1.787|5,889.125|439.87|
|BicchiTangents|1/1|100.0%|0.194|22.954|2,295.434|25.203|0|0|0|13.913|3.081|3.822|2,341.453|114.65|
|BL_Dijkstra|1/1|100.0%|18.614|48.422|4,842.178|38.297|0|0|0|644.862|5.456|2.021|5,532.814|407.21|
|CPRM|30/30|100.0%|10.789|50.870|5,086.995|51.412|0|0|0|8.404|4.313|207.949|5,359.074|391.28|
|DPGrid|1/1|100.0%|10.812|22.179|2,217.870|25.388|0|0|0|11.626|0.026|102.095|2,357.005|116.07|
|GraphBellman|1/1|100.0%|22.179|41.922|4,192.227|37.751|0|0|0|574.672|83.926|1.564|4,890.139|348.29|
|HA&#42;+CG|1/1|100.0%|6.796|29.707|2,970.719|29.610|0|0|0|1.457|0.315|3.843|3,005.944|175.56|
|HJBA|30/30|100.0%|51.687|31.247|3,124.712|38.738|0|0|0|9.284|2.116|3.371|3,178.220|191.36|
|OSEHS|0/1|0.0%|97.021|—|—|—|0|—|—|—|—|—|—|—|
|RRTStarConnect|30/30|100.0%|0.043|37.734|3,773.435|46.599|0|0|0|7.514|1.616|3.274|3,832.437|251.33|
|SmoothBiRRT|24/30|80.0%|42.883|39.182|3,918.211|45.894|0|0|0|7.409|1.645|5.287|3,978.446|264.72|
|TEB|30/30|100.0%|35.668|29.145|2,914.486|28.251|0|0|0|9.838|1.793|6.188|2,960.556|171.40|
|WGRRT|30/30|100.0%|2.584|57.019|5,701.852|61.604|0|0|0|6.171|1.401|2.872|5,773.900|429.31|
|AnytimePSRO|1/1|100.0%|12.273|11.921|1,192.144|16.338|0|0|0|4.840|0.957|70.173|1,284.452|17.75|
|BOMP|1/1|100.0%|27.183|16.210|1,621.004|11.958|0|1|10,000.123|2.050|0.496|23.945|11,659.575|968.87|
|DFTPAV_Path|1/1|100.0%|20.871|24.747|2,474.695|26.303|0|0|0|0.307|0.381|10.159|2,511.845|130.27|
|DL_IAPS_PJSO|1/1|100.0%|7.850|46.004|4,600.411|17.628|0|0|0|0.304|0.485|2.075|4,620.903|323.61|
|Eta3|1/1|100.0%|25.328|13.467|1,346.739|23.777|0|0|0|22.449|0.045|4.017|1,397.026|28.07|
|H_OBCA|1/1|100.0%|16.980|12.213|1,221.312|14.134|0|0|0|3.369|0.051|1.666|1,240.531|13.72|
|HyperplaneOCP|1/1|100.0%|32.242|10.430|1,043.025|18.755|0|0|0|13.396|0.014|15.644|1,090.835|0|
|IndirectOCP|0/1|0.0%|36.187|—|—|—|0|—|—|—|—|—|—|—|
|KinoDeform|30/30|100.0%|3.854|35.723|3,572.293|47.745|0|0|0|3.855|0.127|2.332|3,626.352|232.44|
|LIOM|1/1|100.0%|75.898|28.979|2,897.880|26.330|0|0|0|26.587|7.881|127.763|3,086.441|182.94|
|PointPotentialOCP|0/1|0.0%|10.671|—|—|—|1|—|—|—|—|—|—|—|
|RITP|1/1|100.0%|6.746|32.809|3,280.930|18.466|0|0|0|0.054|0.064|0.822|3,300.337|202.55|
|SE2_NMPC|1/1|100.0%|24.964|10.289|1,028.948|20.527|0|0|0|25.252|9.818|46.265|1,130.810|3.66|
|SLiFS|1/1|100.0%|21.343|26.641|2,664.122|16.822|0|0|0|13.888|5.555|178.794|2,879.181|163.94|
|STC|0/1|0.0%|10.676|—|—|—|0|—|—|—|—|—|—|—|
|TDR_OBCA|1/1|100.0%|38.295|20.853|2,085.338|19.315|0|0|0|8.999|4.120|127.180|2,244.953|105.80|
|TPCKC|1/1|100.0%|77.464|10.316|1,031.647|19.052|0|0|0|145.913|5.309|185.310|1,387.231|27.17|
|TriangleArea|1/1|100.0%|41.363|11.932|1,193.234|31.911|0|0|0|13.490|0.909|102.751|1,342.294|23.05|
|VPF|1/1|100.0%|27.063|25.460|2,546.019|32.981|0|0|0|10.985|1.279|48.382|2,639.647|141.98|
|GuidanceRules|0/1|0.0%|0.002|—|—|—|0|—|—|—|—|—|—|—|
|FeedbackParking|0/1|0.0%|7.971|—|—|—|0|—|—|—|—|—|—|—|
|NeuralFieldParking|1/1|100.0%|6.415|37.827|3,782.745|44.112|0|0|0|13.145|0.002|1.667|3,841.671|252.18|
|HOPE|30/30|100.0%|1.114|30.314|3,031.387|42.111|0|0|0|22.702|0.381|1.649|3,098.229|184.02|

[Case data](cases/Case06.mat) · [Plot data](figures/data/HA_CG_06_01.npz) · [Cost key](#cost-of-an-accepted-plan) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-07)

### Case 07

**End bay · wall and side row.** A wall and a row of vehicles border an end bay. This local layout retains five parked vehicles and one wall from TPCAP case 17.

![Case 07. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-07.png)

**Best contact-free cost 917.558** · IndirectOCP, trial 1.

|Planner|Solved|Success|Plan s|Execution s|100T|Smooth|Open rejects|Contact runs|Contact cost|Final XY|Final yaw|Track|Cost|Loss %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BiRRT_HC|30/30|100.0%|0.009|13.749|1,374.877|22.632|0|0|0|9.293|2.101|2.894|1,411.798|53.86|
|BiRRT_HCR|30/30|100.0%|0.178|42.121|4,212.059|55.298|0|0|0|7.967|0.161|4.283|4,279.768|366.43|
|CC_PRM|30/30|100.0%|0.097|26.152|2,615.239|32.280|0|0|0|7.588|0.240|1.674|2,657.021|189.58|
|LamirauxSmooth|30/30|100.0%|1.151|95.428|9,542.793|184.232|0|0|0|5.271|0.383|7.018|9,739.696|961.48|
|LaumondRS|30/30|100.0%|0.127|18.023|1,802.275|20.390|0|0|0|5.888|1.142|4.660|1,834.355|99.92|
|RTR_TTS|30/30|100.0%|0.018|27.436|2,743.632|28.937|0|0|0|33.534|4.07e-12|121.030|2,927.132|219.01|
|Sinusoid_RTR|30/30|100.0%|1.047|62.630|6,263.042|91.494|0|0|0|29.548|2.72e-05|23.897|6,407.980|598.37|
|BIAGT|1/1|100.0%|0.017|28.943|2,894.269|36.078|0|0|0|13.109|1.535|1.381|2,946.372|221.11|
|BicchiTangents|1/1|100.0%|0.179|20.586|2,058.560|27.575|0|0|0|5.047|0.763|2.749|2,094.695|128.29|
|BL_Dijkstra|1/1|100.0%|25.113|236.173|23,617.336|165.485|0|0|0|206.665|12.827|8.258|24,010.571|2,516.79|
|CPRM|30/30|100.0%|12.394|19.285|1,928.481|20.778|0|0|0|8.091|11.734|852.634|2,821.717|207.52|
|DPGrid|1/1|100.0%|5.887|23.465|2,346.474|31.039|0|0|0|17.952|2.626|163.566|2,561.657|179.18|
|GraphBellman|0/1|0.0%|26.399|—|—|—|0|—|—|—|—|—|—|—|
|HA&#42;+CG|1/1|100.0%|0.246|15.345|1,534.452|17.641|0|0|0|12.457|2.074|10.662|1,577.287|71.90|
|HJBA|30/30|100.0%|49.618|28.093|2,809.323|36.130|0|0|0|8.164|1.588|2.780|2,857.985|211.48|
|OSEHS|1/1|100.0%|0.277|26.893|2,689.346|36.269|0|0|0|2.961|0.690|2.401|2,731.666|197.71|
|RRTStarConnect|30/30|100.0%|0.040|30.461|3,046.062|40.453|0|0|0|9.407|1.985|3.586|3,101.494|238.02|
|SmoothBiRRT|27/30|90.0%|36.560|53.016|5,301.554|62.385|0|0|0|7.844|1.672|8.900|5,382.354|486.60|
|TEB|30/30|100.0%|33.792|15.096|1,509.645|17.403|0|0|0|0.180|0.236|9.901|1,537.366|67.55|
|WGRRT|30/30|100.0%|2.731|43.046|4,304.572|52.512|0|0|0|7.745|1.732|3.424|4,369.984|376.26|
|AnytimePSRO|1/1|100.0%|9.369|8.816|881.581|16.270|0|0|0|3.973|1.849|60.308|963.982|5.06|
|BOMP|1/1|100.0%|8.364|13.379|1,337.883|11.563|0|0|0|9.441|0.658|7.247|1,366.792|48.96|
|DFTPAV_Path|1/1|100.0%|12.112|12.388|1,238.842|15.596|0|0|0|1.364|0.286|13.124|1,269.213|38.33|
|DL_IAPS_PJSO|1/1|100.0%|27.705|33.546|3,354.610|12.495|0|0|0|0.015|0.161|0.913|3,368.193|267.08|
|Eta3|1/1|100.0%|11.558|11.946|1,194.649|15.862|0|0|0|16.281|0.128|2.821|1,229.742|34.02|
|H_OBCA|1/1|100.0%|7.011|10.675|1,067.496|12.057|0|0|0|11.330|0.076|1.279|1,092.239|19.04|
|HyperplaneOCP|1/1|100.0%|5.197|8.782|878.206|16.314|0|0|0|13.233|0.098|31.807|939.657|2.41|
|IndirectOCP|1/1|100.0%|8.018|8.882|888.219|16.499|0|0|0|9.353|1.815|1.671|917.558|0|
|KinoDeform|30/30|100.0%|2.886|32.004|3,200.370|47.074|0|0|0|3.110|0.126|2.265|3,252.945|254.52|
|LIOM|0/1|0.0%|100.089|—|—|—|0|—|—|—|—|—|—|—|
|PointPotentialOCP|1/1|100.0%|4.575|8.947|894.714|21.821|0|0|0|27.658|2.929|81.134|1,028.255|12.06|
|RITP|1/1|100.0%|0.505|20.719|2,071.873|11.537|0|0|0|0.026|0.056|0.611|2,084.104|127.14|
|SE2_NMPC|1/1|100.0%|3.259|8.947|894.700|21.831|0|0|0|26.208|2.616|71.339|1,016.694|10.80|
|SLiFS|1/1|100.0%|13.663|27.866|2,786.575|22.331|0|0|0|13.906|2.763|128.241|2,953.815|221.92|
|STC|1/1|100.0%|2.973|17.595|1,759.481|26.716|0|0|0|18.810|6.976|86.174|1,898.156|106.87|
|TDR_OBCA|1/1|100.0%|46.200|13.738|1,373.826|24.124|0|0|0|9.173|0.735|198.978|1,606.835|75.12|
|TPCKC|1/1|100.0%|5.207|8.651|865.130|16.781|0|0|0|275.204|8.326|807.254|1,972.694|114.99|
|TriangleArea|1/1|100.0%|5.269|8.759|875.901|16.804|0|0|0|12.654|5.681|81.473|992.514|8.17|
|VPF|1/1|100.0%|34.619|9.388|938.833|14.359|0|0|0|2.950|0.083|9.235|965.459|5.22|
|GuidanceRules|0/1|0.0%|0.002|—|—|—|0|—|—|—|—|—|—|—|
|FeedbackParking|0/1|0.0%|0.043|—|—|—|0|—|—|—|—|—|—|—|
|NeuralFieldParking|1/1|100.0%|7.044|29.123|2,912.326|36.538|0|0|0|12.334|0.002|2.870|2,964.072|223.04|
|HOPE|29/30|96.7%|4.426|28.881|2,888.149|46.189|0|1|344.839|30.646|6.695|3.905|3,320.424|261.88|

[Case data](cases/Case07.mat) · [Plot data](figures/data/HA_CG_07_01.npz) · [Cost key](#cost-of-an-accepted-plan) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-08)

### Case 08

**Post enclosure · protected parking pocket.** Six separate posts surround the pocket. The gaps remain open, so the path of a vehicle corner matters as much as the rear-axle path.

![Case 08. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-08.png)

**Best contact-free cost 1,329.114** · HyperplaneOCP, trial 1.

|Planner|Solved|Success|Plan s|Execution s|100T|Smooth|Open rejects|Contact runs|Contact cost|Final XY|Final yaw|Track|Cost|Loss %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BiRRT_HC|30/30|100.0%|0.017|31.998|3,199.813|52.707|0|0|0|9.326|2.181|9.137|3,273.164|146.27|
|BiRRT_HCR|30/30|100.0%|0.055|44.238|4,423.840|60.008|0|0|0|5.562|0.130|5.083|4,494.624|238.17|
|CC_PRM|30/30|100.0%|0.099|36.594|3,659.434|47.812|0|0|0|4.931|0.197|2.945|3,715.318|179.53|
|LamirauxSmooth|30/30|100.0%|1.282|82.565|8,256.482|147.099|0|0|0|23.740|1.82e-05|17.083|8,444.404|535.34|
|LaumondRS|30/30|100.0%|0.461|25.966|2,596.594|31.378|0|0|0|13.032|3.566|1.941|2,646.511|99.12|
|RTR_TTS|30/30|100.0%|0.041|39.125|3,912.521|19.427|0|0|0|18.754|3.30e-11|54.550|4,005.252|201.35|
|Sinusoid_RTR|6/30|20.0%|2.111|100.215|10,021.494|172.659|0|0|0|3.293|2.845|45.111|10,245.402|670.84|
|BIAGT|0/1|0.0%|97.059|—|—|—|0|—|—|—|—|—|—|—|
|BicchiTangents|1/1|100.0%|0.190|28.478|2,847.819|34.561|0|0|0|9.210|2.468|2.516|2,896.574|117.93|
|BL_Dijkstra|1/1|100.0%|12.509|103.439|10,343.867|85.291|0|0|0|321.096|2.929|14.880|10,768.064|710.17|
|CPRM|30/30|100.0%|8.883|63.010|6,301.031|66.282|0|0|0|71.766|62.932|254.322|6,756.333|408.33|
|DPGrid|1/1|100.0%|75.053|29.728|2,972.751|41.131|0|0|0|20.148|1.399|177.106|3,212.535|141.71|
|GraphBellman|0/1|0.0%|18.130|—|—|—|0|—|—|—|—|—|—|—|
|HA&#42;+CG|1/1|100.0%|0.584|23.888|2,388.829|35.962|0|0|0|4.765|1.167|10.087|2,440.810|83.64|
|HJBA|30/30|100.0%|57.314|41.388|4,138.795|51.431|0|0|0|7.133|1.269|2.343|4,200.972|216.07|
|OSEHS|1/1|100.0%|11.883|28.664|2,866.419|34.486|0|0|0|14.110|3.805|2.342|2,921.163|119.78|
|RRTStarConnect|30/30|100.0%|0.053|35.174|3,517.432|50.550|0|0|0|10.065|2.610|3.614|3,584.271|169.67|
|SmoothBiRRT|30/30|100.0%|9.359|42.553|4,255.256|58.169|0|0|0|8.726|2.009|7.472|4,331.633|225.90|
|TEB|30/30|100.0%|36.505|23.888|2,388.828|35.930|0|0|0|2.221|0.653|10.195|2,437.827|83.42|
|WGRRT|30/30|100.0%|0.116|45.018|4,501.786|60.206|0|0|0|9.033|2.364|3.534|4,576.924|244.36|
|AnytimePSRO|1/1|100.0%|11.241|14.946|1,494.607|31.402|0|0|0|14.550|47.606|288.014|1,876.180|41.16|
|BOMP|1/1|100.0%|17.342|18.681|1,868.119|24.655|0|0|0|7.255|1.383|61.012|1,962.424|47.65|
|DFTPAV_Path|0/1|0.0%|4.804|—|—|—|0|—|—|—|—|—|—|—|
|DL_IAPS_PJSO|1/1|100.0%|2.413|50.561|5,056.060|28.172|0|0|0|0.779|0.098|4.869|5,089.979|282.96|
|Eta3|0/1|0.0%|55.811|—|—|—|0|—|—|—|—|—|—|—|
|H_OBCA|1/1|100.0%|20.469|16.426|1,642.616|20.413|0|1|10,001.516|6.465|1.058|3.700|11,675.767|778.46|
|HyperplaneOCP|1/1|100.0%|24.803|12.640|1,264.016|31.819|0|0|0|10.269|2.952|20.058|1,329.114|0|
|IndirectOCP|1/1|100.0%|12.649|13.152|1,315.233|33.240|0|0|0|10.330|2.346|3.443|1,364.591|2.67|
|KinoDeform|29/30|96.7%|3.965|42.438|4,243.830|68.984|0|0|0|2.767|0.145|2.362|4,318.088|224.88|
|LIOM|1/1|100.0%|22.903|23.571|2,357.100|34.626|0|0|0|20.957|12.175|118.410|2,543.269|91.35|
|PointPotentialOCP|0/1|0.0%|93.631|—|—|—|0|—|—|—|—|—|—|—|
|RITP|1/1|100.0%|0.536|49.027|4,902.712|29.596|0|0|0|0.056|0.083|0.421|4,932.868|271.14|
|SE2_NMPC|1/1|100.0%|22.816|12.669|1,266.858|37.931|0|0|0|23.469|2.936|104.468|1,435.663|8.02|
|SLiFS|1/1|100.0%|14.363|26.539|2,653.873|22.650|0|0|0|12.918|10.151|153.323|2,852.914|114.65|
|STC|1/1|100.0%|4.359|14.700|1,469.957|35.794|0|0|0|124.239|74.063|794.631|2,498.684|88.00|
|TDR_OBCA|1/1|100.0%|62.045|23.897|2,389.715|27.367|0|0|0|44.143|121.500|891.203|3,473.928|161.37|
|TPCKC|0/1|0.0%|58.412|—|—|—|0|—|—|—|—|—|—|—|
|TriangleArea|1/1|100.0%|29.441|14.947|1,494.749|40.631|0|0|0|146.135|79.004|803.866|2,564.386|92.94|
|VPF|1/1|100.0%|7.196|15.911|1,591.119|29.574|0|0|0|22.437|13.233|85.603|1,741.967|31.06|
|GuidanceRules|0/1|0.0%|0.021|—|—|—|1|—|—|—|—|—|—|—|
|FeedbackParking|0/1|0.0%|12.986|—|—|—|0|—|—|—|—|—|—|—|
|NeuralFieldParking|1/1|100.0%|4.062|30.217|3,021.725|35.426|0|0|0|7.223|1.957|1.337|3,067.668|130.81|
|HOPE|30/30|100.0%|0.753|30.066|3,006.647|45.140|0|0|0|19.393|5.126|3.482|3,079.787|131.72|

[Case data](cases/Case08.mat) · [Plot data](figures/data/HA_CG_08_01.npz) · [Cost key](#cost-of-an-accepted-plan) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-09)

### Case 09

**Pillar choice · two-sided parking approach.** A pillar interrupts the approach to a curbside slot. The open apron allows approaches on either side of the pillar.

![Case 09. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-09.png)

**Best contact-free cost 2,067.330** · BOMP, trial 1.

|Planner|Solved|Success|Plan s|Execution s|100T|Smooth|Open rejects|Contact runs|Contact cost|Final XY|Final yaw|Track|Cost|Loss %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BiRRT_HC|30/30|100.0%|0.035|39.657|3,965.678|65.175|0|0|0|10.815|2.220|12.138|4,056.027|96.20|
|BiRRT_HCR|30/30|100.0%|0.120|55.863|5,586.277|71.908|0|0|0|6.348|0.077|7.902|5,672.512|174.39|
|CC_PRM|30/30|100.0%|0.224|47.761|4,776.120|57.105|0|0|0|6.214|0.155|4.094|4,843.688|134.30|
|LamirauxSmooth|30/30|100.0%|89.382|566.239|56,623.867|3,397.183|0|0|0|13.580|0.169|182.870|60,217.669|2,812.82|
|LaumondRS|30/30|100.0%|23.230|72.704|7,270.350|70.956|0|0|0|1.863|0.576|1.160|7,344.905|255.28|
|RTR_TTS|20/30|66.7%|6.867|213.575|21,357.493|222.306|0|1|500.100|9.431|0.125|3,037.470|25,126.924|1,115.43|
|Sinusoid_RTR|9/30|30.0%|4.119|137.470|13,747.010|265.379|0|0|0|4.845|1.115|89.946|14,108.294|582.44|
|BIAGT|1/1|100.0%|12.522|65.640|6,563.985|79.710|0|0|0|12.506|2.757|1.002|6,659.959|222.15|
|BicchiTangents|1/1|100.0%|0.228|30.424|3,042.434|30.557|0|0|0|11.230|2.414|0.662|3,087.297|49.34|
|BL_Dijkstra|1/1|100.0%|21.489|43.638|4,363.760|40.311|0|0|0|451.165|101.461|1.577|4,958.275|139.84|
|CPRM|30/30|100.0%|20.499|60.846|6,084.602|63.957|0|0|0|84.860|73.275|197.967|6,504.660|214.64|
|DPGrid|1/1|100.0%|88.662|22.797|2,279.685|25.481|0|0|0|6.641|0.587|70.415|2,382.810|15.26|
|GraphBellman|0/1|0.0%|24.367|—|—|—|0|—|—|—|—|—|—|—|
|HA&#42;+CG|1/1|100.0%|23.381|40.401|4,040.105|51.444|0|0|0|1.342|0.307|2.194|4,095.392|98.10|
|HJBA|30/30|100.0%|52.821|52.113|5,211.299|49.481|0|0|0|11.269|2.421|1.462|5,275.932|155.21|
|OSEHS|1/1|100.0%|4.682|34.401|3,440.128|39.056|0|0|0|2.028|0.449|2.320|3,483.982|68.53|
|RRTStarConnect|30/30|100.0%|0.077|54.025|5,402.474|65.521|0|0|0|11.682|2.361|5.691|5,487.729|165.45|
|SmoothBiRRT|23/30|76.7%|40.837|54.970|5,496.978|70.804|0|0|0|11.272|2.190|9.655|5,590.899|170.44|
|TEB|30/30|100.0%|49.926|40.056|4,005.619|50.486|0|0|0|8.577|1.797|17.954|4,084.432|97.57|
|WGRRT|30/30|100.0%|0.826|66.574|6,657.390|91.228|0|0|0|9.868|2.220|2.933|6,763.639|227.17|
|AnytimePSRO|1/1|100.0%|29.298|20.128|2,012.768|28.108|0|1|10,001.534|227.078|81.703|482.465|12,833.655|520.78|
|BOMP|1/1|100.0%|93.526|18.465|1,846.488|13.545|0|0|0|11.459|2.179|193.659|2,067.330|0|
|DFTPAV_Path|0/1|0.0%|32.411|—|—|—|0|—|—|—|—|—|—|—|
|DL_IAPS_PJSO|1/1|100.0%|42.115|62.754|6,275.354|39.693|0|0|0|0.398|0.155|6.261|6,321.861|205.80|
|Eta3|0/1|0.0%|118.571|—|—|—|0|—|—|—|—|—|—|—|
|H_OBCA|1/1|100.0%|32.846|20.328|2,032.792|26.486|0|1|10,002.743|5.648|2.083|7.791|12,077.542|484.21|
|HyperplaneOCP|0/1|0.0%|113.448|—|—|—|0|—|—|—|—|—|—|—|
|IndirectOCP|0/1|0.0%|61.266|—|—|—|0|—|—|—|—|—|—|—|
|KinoDeform|29/30|96.7%|5.681|37.407|3,740.655|55.234|0|0|0|2.702|0.105|2.478|3,801.174|83.87|
|LIOM|0/1|0.0%|123.880|—|—|—|0|—|—|—|—|—|—|—|
|PointPotentialOCP|0/1|0.0%|123.756|—|—|—|0|—|—|—|—|—|—|—|
|RITP|1/1|100.0%|23.382|61.116|6,111.595|40.745|0|1|10,000.260|0.067|0.088|0.808|16,153.563|681.37|
|SE2_NMPC|0/1|0.0%|113.684|—|—|—|0|—|—|—|—|—|—|—|
|SLiFS|1/1|100.0%|33.329|26.971|2,697.062|38.827|0|0|0|11.645|6.759|172.632|2,926.925|41.58|
|STC|1/1|100.0%|30.241|32.989|3,298.881|91.441|0|0|0|63.792|24.777|587.117|4,066.008|96.68|
|TDR_OBCA|0/1|0.0%|114.151|—|—|—|0|—|—|—|—|—|—|—|
|TPCKC|0/1|0.0%|122.133|—|—|—|0|—|—|—|—|—|—|—|
|TriangleArea|1/1|100.0%|30.490|20.457|2,045.685|32.929|0|1|10,000.195|220.713|90.743|476.938|12,867.202|522.41|
|VPF|1/1|100.0%|28.645|22.946|2,294.581|42.072|0|0|0|15.221|8.788|57.959|2,418.621|16.99|
|GuidanceRules|0/1|0.0%|0.018|—|—|—|1|—|—|—|—|—|—|—|
|FeedbackParking|0/1|0.0%|0.168|—|—|—|0|—|—|—|—|—|—|—|
|NeuralFieldParking|1/1|100.0%|8.049|63.772|6,377.177|95.243|0|0|0|13.686|0.035|2.270|6,488.411|213.85|
|HOPE|29/30|96.7%|14.976|583.503|58,350.255|1,493.146|0|1|344.843|11.609|2.647|279.097|60,481.597|2,825.59|

[Case data](cases/Case09.mat) · [Plot data](figures/data/HA_CG_09_01.npz) · [Cost key](#cost-of-an-accepted-plan) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-10)

### Case 10

**Wall-side bay · parking at aisle end.** A side wall bounds the bay at the end of the aisle. The goal leaves about 0.51 m behind the vehicle at the back wall.

![Case 10. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-10.png)

**Best contact-free cost 1,176.581** · HyperplaneOCP, trial 1.

|Planner|Solved|Success|Plan s|Execution s|100T|Smooth|Open rejects|Contact runs|Contact cost|Final XY|Final yaw|Track|Cost|Loss %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BiRRT_HC|30/30|100.0%|0.039|55.815|5,581.461|93.069|0|0|0|8.162|2.089|17.504|5,702.285|384.65|
|BiRRT_HCR|30/30|100.0%|0.158|71.390|7,139.035|91.310|0|0|0|7.079|0.153|7.997|7,245.574|515.82|
|CC_PRM|30/30|100.0%|0.461|53.250|5,324.975|62.688|0|0|0|7.231|0.241|4.758|5,399.893|358.95|
|LamirauxSmooth|30/30|100.0%|16.443|55.424|5,542.373|101.055|0|0|0|27.505|0.103|8.902|5,679.938|382.75|
|LaumondRS|30/30|100.0%|15.966|32.777|3,277.737|30.325|0|0|0|0.786|0.587|1.624|3,311.059|181.41|
|RTR_TTS|30/30|100.0%|0.032|60.451|6,045.148|28.131|0|0|0|41.817|4.00e-12|138.097|6,253.194|431.47|
|Sinusoid_RTR|8/30|26.7%|6.141|125.440|12,543.971|203.353|0|0|0|13.914|0.412|52.577|12,814.227|989.11|
|BIAGT|1/1|100.0%|3.717|69.591|6,959.079|55.019|0|0|0|4.861|1.107|1.168|7,021.235|496.75|
|BicchiTangents|1/1|100.0%|0.205|42.102|4,210.199|54.082|0|0|0|4.595|1.396|2.038|4,272.310|263.11|
|BL_Dijkstra|1/1|100.0%|7.598|45.140|4,514.017|35.500|0|0|0|456.851|26.994|17.902|5,051.263|329.32|
|CPRM|30/30|100.0%|10.080|79.289|7,928.859|81.643|0|0|0|8.883|6.349|178.533|8,204.267|597.30|
|DPGrid|1/1|100.0%|5.951|24.520|2,452.013|22.708|0|0|0|12.203|1.070|126.680|2,614.673|122.23|
|GraphBellman|0/1|0.0%|23.417|—|—|—|0|—|—|—|—|—|—|—|
|HA&#42;+CG|1/1|100.0%|16.146|34.883|3,488.287|36.181|0|0|0|8.573|0.853|5.353|3,539.248|200.81|
|HJBA|30/30|100.0%|51.342|48.947|4,894.739|44.900|0|0|0|6.863|1.492|1.629|4,949.624|320.68|
|OSEHS|0/1|0.0%|97.039|—|—|—|0|—|—|—|—|—|—|—|
|RRTStarConnect|30/30|100.0%|0.112|68.269|6,826.911|82.290|0|0|0|9.023|1.989|7.579|6,927.792|488.81|
|SmoothBiRRT|12/30|40.0%|75.445|55.435|5,543.516|67.261|0|0|0|8.504|2.076|10.683|5,632.040|378.68|
|TEB|30/30|100.0%|38.511|34.348|3,434.789|35.096|0|0|0|8.375|1.233|8.660|3,488.154|196.47|
|WGRRT|29/30|96.7%|3.754|62.498|6,249.823|73.879|0|0|0|7.290|1.757|4.933|6,337.682|438.65|
|AnytimePSRO|1/1|100.0%|19.723|15.222|1,522.176|17.176|0|0|0|5.860|3.353|116.588|1,665.153|41.52|
|BOMP|1/1|100.0%|57.967|19.075|1,907.524|12.813|0|1|10,001.514|9.543|1.724|94.162|12,027.280|922.22|
|DFTPAV_Path|1/1|100.0%|25.067|29.469|2,946.933|34.655|0|0|0|20.578|0.013|5.163|3,007.341|155.60|
|DL_IAPS_PJSO|1/1|100.0%|16.245|47.032|4,703.155|24.469|0|0|0|0.131|0.174|2.939|4,730.867|302.09|
|Eta3|1/1|100.0%|55.686|17.267|1,726.716|32.520|0|1|10,000.750|19.333|0.023|1.898|11,781.241|901.31|
|H_OBCA|1/1|100.0%|23.275|15.179|1,517.944|14.631|0|1|10,000.985|10.257|0.085|3.503|11,547.405|881.44|
|HyperplaneOCP|1/1|100.0%|64.686|11.420|1,141.971|19.347|0|0|0|9.209|0.115|5.939|1,176.581|0|
|IndirectOCP|1/1|100.0%|33.560|11.773|1,177.329|21.345|0|0|0|10.973|1.211|2.984|1,213.841|3.17|
|KinoDeform|29/30|96.7%|7.311|40.307|4,030.726|54.985|0|0|0|2.948|0.090|2.748|4,091.496|247.74|
|LIOM|0/1|0.0%|116.638|—|—|—|0|—|—|—|—|—|—|—|
|PointPotentialOCP|1/1|100.0%|22.373|13.966|1,396.638|31.473|0|1|10,002.068|61.711|1.457|70.885|11,564.231|882.87|
|RITP|1/1|100.0%|16.072|42.021|4,202.082|23.329|0|0|0|0.265|0.033|0.865|4,226.574|259.22|
|SE2_NMPC|1/1|100.0%|95.032|11.433|1,143.327|27.633|0|0|0|24.092|0.511|46.445|1,242.008|5.56|
|SLiFS|1/1|100.0%|47.459|26.719|2,671.917|42.468|0|0|0|16.902|4.785|218.333|2,954.405|151.10|
|STC|0/1|0.0%|23.159|—|—|—|0|—|—|—|—|—|—|—|
|TDR_OBCA|1/1|100.0%|24.691|26.232|2,623.173|31.878|0|1|10,003.909|5.296|2.817|411.379|13,078.451|1,011.56|
|TPCKC|1/1|100.0%|105.701|12.599|1,259.944|23.137|0|1|10,011.067|25.453|3.291|112.913|11,435.805|871.95|
|TriangleArea|1/1|100.0%|20.937|15.182|1,518.226|32.453|0|0|0|7.399|5.824|179.705|1,743.606|48.19|
|VPF|1/1|100.0%|17.269|15.185|1,518.472|26.913|0|0|0|7.673|5.497|33.974|1,592.529|35.35|
|GuidanceRules|0/1|0.0%|0.017|—|—|—|1|—|—|—|—|—|—|—|
|FeedbackParking|0/1|0.0%|14.176|—|—|—|0|—|—|—|—|—|—|—|
|NeuralFieldParking|1/1|100.0%|7.340|53.514|5,351.433|54.699|0|0|0|6.283|0.014|0.991|5,413.420|360.10|
|HOPE|24/30|80.0%|20.865|84.588|8,458.834|126.050|0|0|0|26.770|6.386|5.678|8,623.719|632.95|

[Case data](cases/Case10.mat) · [Plot data](figures/data/HA_CG_10_01.npz) · [Cost key](#cost-of-an-accepted-plan) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-11)

### Case 11

**Tandem carport · rear position parking.** The target lies behind an occupied tandem space. Four roof-support columns constrain the approach along the sides of the carport.

![Case 11. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-11.png)

**Best contact-free cost 930.552** · SE2_NMPC, trial 1.

|Planner|Solved|Success|Plan s|Execution s|100T|Smooth|Open rejects|Contact runs|Contact cost|Final XY|Final yaw|Track|Cost|Loss %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BiRRT_HC|30/30|100.0%|0.033|44.303|4,430.343|76.381|0|0|0|10.924|2.084|14.719|4,534.451|387.29|
|BiRRT_HCR|30/30|100.0%|0.095|59.412|5,941.151|76.750|0|0|0|6.448|0.132|7.239|6,031.720|548.19|
|CC_PRM|30/30|100.0%|0.143|45.487|4,548.654|58.261|0|0|0|7.143|0.226|4.063|4,618.346|396.30|
|LamirauxSmooth|30/30|100.0%|2.377|106.765|10,676.464|203.137|0|0|0|14.777|0.027|24.135|10,918.540|1,073.34|
|LaumondRS|30/30|100.0%|0.951|38.256|3,825.638|34.009|0|0|0|10.178|2.421|0.637|3,872.884|316.19|
|RTR_TTS|30/30|100.0%|0.059|22.201|2,220.133|28.893|0|0|0|34.074|7.69e-10|92.368|2,375.468|155.28|
|Sinusoid_RTR|30/30|100.0%|0.331|24.983|2,498.339|35.328|0|0|0|12.494|0.560|19.659|2,566.381|175.79|
|BIAGT|1/1|100.0%|0.161|39.689|3,968.926|51.333|0|0|0|2.334|0.254|0.467|4,023.314|332.36|
|BicchiTangents|1/1|100.0%|0.220|24.695|2,469.525|29.664|0|0|0|2.386|0.642|0.530|2,502.746|168.95|
|BL_Dijkstra|1/1|100.0%|19.079|42.360|4,235.988|33.744|0|0|0|314.627|31.257|0.379|4,615.994|396.05|
|CPRM|30/30|100.0%|9.525|44.583|4,458.294|46.468|0|1|334.713|24.412|18.193|262.067|5,144.147|452.81|
|DPGrid|1/1|100.0%|22.634|25.332|2,533.227|25.223|0|0|0|26.085|0.975|157.234|2,742.743|194.74|
|GraphBellman|0/1|0.0%|16.593|—|—|—|0|—|—|—|—|—|—|—|
|HA&#42;+CG|1/1|100.0%|0.852|22.306|2,230.568|24.122|0|0|0|1.640|0.118|0.753|2,257.202|142.57|
|HJBA|30/30|100.0%|56.545|51.519|5,151.869|60.625|0|0|0|8.773|0.896|4.503|5,226.667|461.67|
|OSEHS|1/1|100.0%|0.719|24.488|2,448.836|32.867|0|0|0|7.543|1.527|0.554|2,491.327|167.73|
|RRTStarConnect|30/30|100.0%|0.085|47.921|4,792.129|61.406|0|0|0|11.617|2.495|4.836|4,872.483|423.61|
|SmoothBiRRT|30/30|100.0%|7.753|46.687|4,668.665|56.327|0|0|0|11.727|2.532|5.990|4,745.242|409.94|
|TEB|30/30|100.0%|29.646|22.258|2,225.849|23.654|0|0|0|12.719|2.436|2.709|2,267.366|143.66|
|WGRRT|28/30|93.3%|6.081|55.057|5,505.687|69.458|0|0|0|7.328|1.722|3.687|5,587.881|500.49|
|AnytimePSRO|1/1|100.0%|24.256|10.663|1,066.289|19.647|0|0|0|27.848|22.609|65.691|1,202.083|29.18|
|BOMP|1/1|100.0%|7.727|12.672|1,267.191|17.211|0|0|0|10.236|0.771|27.549|1,322.958|42.17|
|DFTPAV_Path|0/1|0.0%|23.213|—|—|—|0|—|—|—|—|—|—|—|
|DL_IAPS_PJSO|1/1|100.0%|1.448|52.086|5,208.597|21.727|0|0|0|0.191|0.099|0.628|5,231.241|462.17|
|Eta3|1/1|100.0%|16.391|12.078|1,207.801|21.004|0|0|0|11.646|0.122|1.774|1,242.346|33.51|
|H_OBCA|1/1|100.0%|10.848|11.599|1,159.912|16.205|0|0|0|0.219|0.278|2.383|1,178.997|26.70|
|HyperplaneOCP|1/1|100.0%|51.888|8.839|883.879|21.227|0|0|0|11.333|4.012|11.102|931.552|0.11|
|IndirectOCP|1/1|100.0%|11.376|8.978|897.815|22.260|0|0|0|10.521|0.787|1.817|933.200|0.28|
|KinoDeform|25/30|83.3%|10.762|33.685|3,368.529|51.202|0|0|0|2.998|0.128|1.821|3,424.677|268.03|
|LIOM|0/1|0.0%|100.922|—|—|—|0|—|—|—|—|—|—|—|
|PointPotentialOCP|1/1|100.0%|56.523|9.419|941.912|22.665|0|0|0|15.560|7.383|51.077|1,038.596|11.61|
|RITP|1/1|100.0%|1.375|37.224|3,722.353|19.511|0|0|0|0.091|0.132|0.380|3,742.468|302.18|
|SE2_NMPC|1/1|100.0%|28.075|8.770|877.010|22.342|0|0|0|14.801|1.605|14.794|930.552|0|
|SLiFS|1/1|100.0%|13.572|26.805|2,680.493|58.475|0|0|0|31.823|0.594|127.801|2,899.186|211.56|
|STC|0/1|0.0%|9.292|—|—|—|0|—|—|—|—|—|—|—|
|TDR_OBCA|1/1|100.0%|25.240|23.331|2,333.109|28.604|0|0|0|27.912|18.603|648.567|3,056.795|228.49|
|TPCKC|0/1|0.0%|78.905|—|—|—|0|—|—|—|—|—|—|—|
|TriangleArea|1/1|100.0%|10.973|10.537|1,053.709|23.250|0|0|0|34.387|39.120|79.521|1,229.987|32.18|
|VPF|1/1|100.0%|25.592|13.644|1,364.441|20.892|0|0|0|5.618|1.730|13.172|1,405.853|51.08|
|GuidanceRules|0/1|0.0%|0.002|—|—|—|0|—|—|—|—|—|—|—|
|FeedbackParking|0/1|0.0%|4.493|—|—|—|0|—|—|—|—|—|—|—|
|NeuralFieldParking|1/1|100.0%|4.323|26.480|2,647.974|34.905|0|0|0|11.072|2.499|0.618|2,697.068|189.84|
|HOPE|28/30|93.3%|8.083|260.426|26,042.602|524.437|1|0|0|30.374|6.802|17.163|26,621.378|2,760.81|

[Case data](cases/Case11.mat) · [Plot data](figures/data/HA_CG_11_01.npz) · [Cost key](#cost-of-an-accepted-plan) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-12)

### Case 12

**Offset doorway · wall-side garage parking.** A 3.6 m opening leads into a garage. Its centerline lies 3.0 m from the wall-side target centerline, requiring lateral repositioning inside.

![Case 12. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-12.png)

**Best contact-free cost 1,201.864** · IndirectOCP, trial 1.

|Planner|Solved|Success|Plan s|Execution s|100T|Smooth|Open rejects|Contact runs|Contact cost|Final XY|Final yaw|Track|Cost|Loss %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BiRRT_HC|30/30|100.0%|0.035|32.181|3,218.098|52.515|0|0|0|9.353|1.932|9.982|3,291.880|173.90|
|BiRRT_HCR|30/30|100.0%|0.120|43.635|4,363.483|56.282|0|0|0|7.736|0.044|4.670|4,432.216|268.78|
|CC_PRM|30/30|100.0%|1.079|49.059|4,905.857|60.847|0|0|0|6.232|0.191|4.007|4,977.135|314.12|
|LamirauxSmooth|30/30|100.0%|14.333|135.851|13,585.108|262.295|0|0|0|10.375|1.023|16.910|13,875.711|1,054.52|
|LaumondRS|30/30|100.0%|12.232|36.734|3,673.427|35.620|0|0|0|13.243|3.002|1.166|3,726.458|210.06|
|RTR_TTS|19/30|63.3%|8.927|795.977|79,597.748|700.741|0|0|0|8.732|0.044|961.979|81,269.243|6,661.93|
|Sinusoid_RTR|3/30|10.0%|5.566|206.750|20,675.010|472.245|0|0|0|6.248|1.339|158.553|21,313.394|1,673.36|
|BIAGT|1/1|100.0%|3.208|51.616|5,161.649|54.092|0|0|0|9.954|2.167|1.175|5,229.037|335.08|
|BicchiTangents|1/1|100.0%|0.212|30.223|3,022.304|31.774|0|0|0|10.140|2.322|0.489|3,067.029|155.19|
|BL_Dijkstra|1/1|100.0%|29.621|45.177|4,517.706|44.113|0|0|0|764.376|8.071|1.215|5,335.481|343.93|
|CPRM|28/30|93.3%|7.117|70.756|7,075.567|76.433|0|0|0|42.163|42.698|112.659|7,349.520|511.51|
|DPGrid|1/1|100.0%|27.640|24.982|2,498.239|26.337|0|0|0|10.457|2.199|59.856|2,597.089|116.09|
|GraphBellman|0/1|0.0%|19.430|—|—|—|0|—|—|—|—|—|—|—|
|HA&#42;+CG|1/1|100.0%|12.307|32.485|3,248.465|32.004|0|0|0|6.780|1.390|1.350|3,289.989|173.74|
|HJBA|30/30|100.0%|54.252|41.479|4,147.893|41.749|0|0|0|10.022|2.268|1.826|4,203.757|249.77|
|OSEHS|1/1|100.0%|15.006|32.137|3,213.667|33.448|0|0|0|15.509|3.481|1.295|3,267.401|171.86|
|RRTStarConnect|30/30|100.0%|0.221|41.810|4,181.012|49.781|0|0|0|10.945|2.468|3.681|4,247.888|253.44|
|SmoothBiRRT|15/30|50.0%|71.390|44.500|4,449.975|51.814|0|0|0|13.148|3.000|4.751|4,522.688|276.31|
|TEB|30/30|100.0%|38.343|32.269|3,226.913|30.848|0|0|0|7.430|1.460|12.238|3,278.889|172.82|
|WGRRT|30/30|100.0%|4.167|51.916|5,191.616|63.164|0|0|0|6.807|1.647|2.090|5,265.324|338.10|
|AnytimePSRO|1/1|100.0%|23.200|12.153|1,215.281|26.255|0|0|0|30.654|48.290|414.208|1,734.688|44.33|
|BOMP|1/1|100.0%|56.048|17.998|1,799.785|13.137|0|0|0|0.362|0.082|57.497|1,870.863|55.66|
|DFTPAV_Path|1/1|100.0%|19.597|19.351|1,935.081|25.130|0|0|0|0.448|0.183|7.028|1,967.870|63.73|
|DL_IAPS_PJSO|1/1|100.0%|24.193|45.446|4,544.641|20.834|0|0|0|0.617|0.958|2.900|4,569.950|280.24|
|Eta3|1/1|100.0%|37.138|18.344|1,834.446|26.034|0|1|10,000.815|6.883|0.171|4.967|11,873.316|887.91|
|H_OBCA|1/1|100.0%|33.762|13.517|1,351.683|16.409|0|1|10,001.032|1.986|0.060|3.555|11,374.725|846.42|
|HyperplaneOCP|1/1|100.0%|19.610|11.808|1,180.790|27.145|0|0|0|7.689|0.175|6.551|1,222.349|1.70|
|IndirectOCP|1/1|100.0%|26.023|11.642|1,164.234|22.122|0|0|0|10.641|2.250|2.616|1,201.864|0|
|KinoDeform|27/30|90.0%|10.101|39.798|3,979.810|61.674|0|0|0|1.635|0.150|2.179|4,045.447|236.60|
|LIOM|1/1|100.0%|77.034|33.172|3,317.227|46.674|0|0|0|30.866|9.964|214.302|3,619.032|201.12|
|PointPotentialOCP|1/1|100.0%|21.027|11.860|1,186.048|28.512|0|1|10,001.259|5.584|0.298|28.207|11,249.908|836.04|
|RITP|1/1|100.0%|12.180|54.857|5,485.706|25.188|0|0|0|0.014|0.059|0.375|5,511.343|358.57|
|SE2_NMPC|1/1|100.0%|83.756|11.823|1,182.310|28.706|0|0|0|21.537|0.166|110.537|1,343.255|11.76|
|SLiFS|1/1|100.0%|22.087|26.659|2,665.950|16.699|0|0|0|27.560|6.802|165.921|2,882.931|139.87|
|STC|0/1|0.0%|20.398|—|—|—|0|—|—|—|—|—|—|—|
|TDR_OBCA|1/1|100.0%|53.000|20.444|2,044.385|29.649|0|0|0|29.244|74.530|274.129|2,451.937|104.01|
|TPCKC|0/1|0.0%|111.888|—|—|—|0|—|—|—|—|—|—|—|
|TriangleArea|1/1|100.0%|27.965|12.053|1,205.350|28.386|0|0|0|84.719|78.751|1,160.414|2,557.619|112.80|
|VPF|1/1|100.0%|36.559|12.521|1,252.141|20.286|0|0|0|40.221|25.766|117.334|1,455.748|21.12|
|GuidanceRules|0/1|0.0%|0.002|—|—|—|0|—|—|—|—|—|—|—|
|FeedbackParking|0/1|0.0%|9.177|—|—|—|0|—|—|—|—|—|—|—|
|NeuralFieldParking|1/1|100.0%|5.270|42.793|4,279.310|49.112|0|0|0|5.205|1.049|1.907|4,336.582|260.82|
|HOPE|30/30|100.0%|7.328|403.449|40,344.942|721.418|0|0|0|10.308|2.272|26.033|41,104.974|3,320.10|

[Case data](cases/Case12.mat) · [Plot data](figures/data/HA_CG_12_01.npz) · [Cost key](#cost-of-an-accepted-plan) · [Overall results](#overall-results) · [All scenes](#parking-scenes)

## Run and verify

Use Python 3.12 from the repository root. Verification of saved commands needs NumPy and SciPy. Fresh NMPC runs also need CasADi with IPOPT.

~~~sh
python -m pip install -r scoring/requirements.txt
python verify_release.py
python verify_release.py --replay
python scoring/aggregate.py
python survey/audit.py
python survey/contrasts.py
python protocol/build_guide.py --check
python scoring/check_cg.py
python results/build_readme.py --check
~~~

The first check verifies file hashes, the planner registry, trial identifiers, cost components, case minima, losses and the tables on this page. The replay check integrates stored control signals for [43 individual examples](results/examples) at steps of at most 1 ms and checks scores and final pose errors. To inspect one example, run the following command. Append `--retrack` to solve the tracking problem again.

~~~sh
python scoring/evaluate.py results/examples/HA_CG_01_01.mat
~~~

### Run a planner

Follow [SETUP.md](SETUP.md) for MATLAB, external solvers, compiled modules, policy weights and preprocessing. In a fresh MATLAB session at the repository root, run one trial and prepare its scoring input.

~~~matlab
[result, receipt] = RunAndExport('HA_CG',1,1,'runs');
~~~

From the same directory, use Python to score the returned plan and save a replay file.

~~~sh
python scoring/evaluate.py runs/receipts/HA_CG_01_01.json --archive runs/example.mat --out runs/score.json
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

### Data behind the figures and tables

[Trial records](results/trials400.json) retain the original planner timings, inputs to the cost function and counts for both contact checks. [Method records](results/methods.json) supply the categories, citations and review membership. Each scored trial includes signed final coordinate errors and absolute wrapped heading error. The release includes freshly tracked trajectories and replays of unchanged plans with recorded NMPC commands. Execution includes the terminal hold whenever required. The workbook and the README share the same results.

Run `python results/build_readme.py` to regenerate this page. With Matplotlib installed, `python figures/draw_cases.py` regenerates the twelve current case plots. The [plot files](figures/data) contain the reconstructed path (x, y, heading), the full timed reference (t, x, y, heading, speed, steering), the 400 optimization poses and timestamps, and 1,501 display samples (time, reference speed, tracked speed, tracked x and y). Collision counts use the original scoring grids. Run python figures/draw_overview.py to draw the survey overview from those same paths.
