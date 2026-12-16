# CommonParking

**43 planners · 12 parking tasks · 5,736 timed attempts**

[Scenes](#parking-scenes) · [Overall results](#overall-results) · [Methods and publications](#methods-and-publications) · [Adaptations](#implementation-adaptations) · [Timing](#timing-and-repeatability) · [Scoring](#how-scoring-works) · [Case tables](#results-by-case) · [Run and verify](#run-and-verify) · [Download Excel](results/CommonParking.xlsx?raw=true)

CommonParking compares planning success, planning time and the quality of the executed maneuver on twelve static maps. The planner and the simulated vehicle have separate clocks. Only the closed-loop execution time enters the cost.

## Parking scenes

![The twelve parking scenes in survey Figure 9, with gray obstacles, a green starting vehicle, a red goal and blue planned footprints.](figures/survey-fig9.png)

**Survey Fig. 9.** Read left to right, then top to bottom. Gray polygons are obstacles. Green and red arrows show the initial and target headings. The blue line traces the rear-axle midpoint. Translucent rectangles show the physical vehicle about every 0.8 m along an open-loop path produced by hybrid A\* search and conjugate-gradient smoothing (HA_CG).

The [survey figure (PDF)](figures/survey-fig9.pdf) and the [case tables](#results-by-case) use the same HA_CG trial on each map. Each case plot pairs its footprints with the reference and tracked speeds.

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
| Plan s | Mean wall time over **all** attempts, including failures and overruns. It includes the measured case-specific search whenever a planner uses that input. See [timing](#timing-and-repeatability). |
| Execution s | Simulated time from the first vehicle state through completion of tracking and any stop at the end. Average valid trials within each case, then give solved cases equal weight. |
| Loss % | For each valid attempt, compute **100 × max(J − J<sub>best</sub>, 1000q) / J<sub>best</sub>**. J<sub>best</sub> is the lowest contact-free cost observed in the same case across all planners and trials. Average within each case, then give equal weight to each case with a valid result. Lower is better. |
| Cases | Number of cases that contribute to mean loss. A zero loss counts. A case with no valid output contributes to the failure rate and stays out of the loss mean. |

**5,304 of 5,736 attempts returned valid plans.** The open-loop checks rejected 9 submissions for contact. The [starting-state audit](results/initial_states.json) covers all 43 planners. Every scored reference starts from rest with straight front wheels.

|Planner|Family|Survey|Solved|Success|Plan s|Execution s|Loss %|Cases|
|---|---|:---:|---:|---:|---:|---:|---:|---:|
|[BiRRT_HC](planners/BiRRT_HC)|Geometric|○|359/360|99.7%|0.496|35.024|209.43|12/12|
|[BiRRT_HCR](planners/BiRRT_HCR)|Geometric|×|340/360|94.4%|6.910|47.824|323.10|12/12|
|[CC_PRM](planners/CC_PRM)|Geometric|○|360/360|100.0%|1.522|44.239|284.98|12/12|
|[LamirauxSmooth](planners/LamirauxSmooth)|Geometric|○|360/360|100.0%|9.361|167.013|1,232.88|12/12|
|[LaumondRS](planners/LaumondRS)|Geometric|○|360/360|100.0%|6.325|36.326|208.93|12/12|
|[RTR_TTS](planners/RTR_TTS)|Geometric|×|326/360|90.6%|1.978|158.253|1,281.62|12/12|
|[Sinusoid_RTR](planners/Sinusoid_RTR)|Geometric|○|199/360|55.3%|3.098|102.954|785.00|12/12|
|[BIAGT](planners/BIAGT)|Sampling and search|×|11/12|91.7%|10.089|48.804|327.85|11/12|
|[BicchiTangents](planners/BicchiTangents)|Sampling and search|×|10/12|83.3%|0.191|25.856|129.18|10/12|
|[BL_Dijkstra](planners/BL_Dijkstra)|Sampling and search|○|11/12|91.7%|19.822|82.081|811.49|11/12|
|[CPRM](planners/CPRM)|Sampling and search|○|347/360|96.4%|12.575|50.896|367.75|12/12|
|[DPGrid](planners/DPGrid)|Sampling and search|×|11/12|91.7%|30.160|22.824|116.82|11/12|
|[GraphBellman](planners/GraphBellman)|Sampling and search|×|1/12|8.3%|24.121|41.922|494.93|1/12|
|[HA_CG](planners/HA_CG)|Sampling and search|○|12/12|100.0%|7.533|25.660|126.15|12/12|
|[HJBA](planners/HJBA)|Sampling and search|○|360/360|100.0%|0.655|37.123|224.72|12/12|
|[OSEHS](planners/OSEHS)|Sampling and search|○|9/12|75.0%|30.419|27.931|139.18|9/12|
|[RRTStarConnect](planners/RRTStarConnect)|Sampling and search|○|360/360|100.0%|0.359|39.741|248.44|12/12|
|[SmoothBiRRT](planners/SmoothBiRRT)|Sampling and search|×|265/360|73.6%|40.286|46.633|322.94|11/12|
|[TEB](planners/TEB)|Sampling and search|○|360/360|100.0%|17.766|26.756|135.98|12/12|
|[WGRRT](planners/WGRRT)|Sampling and search|○|354/360|98.3%|2.447|53.319|372.93|12/12|
|[AnytimePSRO](planners/AnytimePSRO)|Numerical optimization|×|12/12|100.0%|9.573|14.700|37.27|12/12|
|[BOMP](planners/BOMP)|Numerical optimization|○|11/12|91.7%|15.807|17.039|53.48|11/12|
|[DFTPAV_Path](planners/DFTPAV_Path)|Numerical optimization|○|9/12|75.0%|14.846|27.034|142.48|9/12|
|[DL_IAPS_PJSO](planners/DL_IAPS_PJSO)|Numerical optimization|○|12/12|100.0%|13.582|44.617|285.89|12/12|
|[Eta3](planners/Eta3)|Numerical optimization|×|10/12|83.3%|34.199|14.968|40.78|10/12|
|[H_OBCA](planners/H_OBCA)|Numerical optimization|○|12/12|100.0%|11.208|13.562|18.88|12/12|
|[HyperplaneOCP](planners/HyperplaneOCP)|Numerical optimization|×|11/12|91.7%|29.036|10.655|1.19|11/12|
|[IndirectOCP](planners/IndirectOCP)|Numerical optimization|○|9/12|75.0%|14.789|10.541|0.98|9/12|
|[KinoDeform](planners/KinoDeform)|Numerical optimization|×|332/360|92.2%|7.546|34.380|204.31|12/12|
|[LIOM](planners/LIOM)|Numerical optimization|○|12/12|100.0%|36.871|35.320|235.15|12/12|
|[PointPotentialOCP](planners/PointPotentialOCP)|Numerical optimization|○|8/12|66.7%|45.695|12.298|28.75|8/12|
|[RITP](planners/RITP)|Numerical optimization|○|12/12|100.0%|6.598|41.260|251.89|12/12|
|[SE2_NMPC](planners/SE2_NMPC)|Numerical optimization|○|9/12|75.0%|46.596|10.217|5.51|9/12|
|[SLiFS](planners/SLiFS)|Numerical optimization|×|12/12|100.0%|15.922|31.962|191.44|12/12|
|[STC](planners/STC)|Numerical optimization|×|8/12|66.7%|11.372|25.286|169.60|8/12|
|[TDR_OBCA](planners/TDR_OBCA)|Numerical optimization|○|11/12|91.7%|24.380|19.347|110.98|11/12|
|[TPCKC](planners/TPCKC)|Numerical optimization|○|8/12|66.7%|53.952|10.433|71.19|8/12|
|[TriangleArea](planners/TriangleArea)|Numerical optimization|○|12/12|100.0%|9.564|13.628|33.02|12/12|
|[VPF](planners/VPF)|Numerical optimization|○|12/12|100.0%|12.366|19.645|83.32|12/12|
|[GuidanceRules](planners/GuidanceRules)|Knowledge-based|○|1/12|8.3%|0.030|16.597|62.03|1/12|
|[FeedbackParking](planners/FeedbackParking)|Simulation-based|○|4/12|33.3%|5.923|54.180|516.55|4/12|
|[NeuralFieldParking](planners/NeuralFieldParking)|Simulation-based|○|12/12|100.0%|6.718|39.624|240.03|12/12|
|[HOPE](planners/HOPE)|Learning-based|○|350/360|97.2%|1.542|146.373|978.64|12/12|

[Back to scenes](#parking-scenes) · [Case tables](#results-by-case) · [How scoring works](#how-scoring-works)

## Methods and publications

Each row identifies the motion-generation mechanism and links to the source by DOI. The family follows the main contribution of the paper. A method can use a numerical refinement step while belonging to another family. For example, HA_CG uses search to find a route and optimization to refine it. The [mesh list](scoring/mesh_methods.json) separately identifies all 21 implementations evaluated at 400 optimization configurations.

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
|[HA_CG](planners/HA_CG)|○|A hybrid A\* search connects continuous vehicle poses, then conjugate-gradient optimization smooths the path.|[Dmitri Dolgov et al., “Path planning for autonomous vehicles in unknown semi-structured environments,” International Journal of Robotics Research, 2010.](https://doi.org/10.1177/0278364909359210)|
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
|[HA_CG](planners/HA_CG)|○|Yes|Yes|Generate the guide at 80% of the steering curvature limit. Use conjugate-gradient smoothing with the body allowance already applied and time each uninterrupted forward or reverse run.|
|[HJBA](planners/HJBA)|○|No|No|Precompute case guidance for the common geometry. Run the bidirectional search with up to eight workers and allow steering stops in the path clock.|
|[OSEHS](planners/OSEHS)|○|No|No|Sample 24 circle directions. Decrease the step factor from 0.5 to 0.0625 and enforce a minimum step of 0.015 m.|
|[RRTStarConnect](planners/RRTStarConnect)|○|No|No|Use the shared vehicle turning radius and body footprint for tree connections. Allow stopped steering when assigning time to the resulting path.|
|[SmoothBiRRT](planners/SmoothBiRRT)|×|No|No|Use the 4 × 2 cover with no extra mirror allowance. Preserve the third-tree smoothing stage and time its path with steering stops.|
|[TEB](planners/TEB)|○|Yes|Yes|Initialize with stops at reversals. Use weights of 100,000,000 for actuator limits, 1,000,000 for dynamics and 100,000 for obstacles, with ten LM iterations per configured stage.|
|[WGRRT](planners/WGRRT)|○|No|No|Add 100 nodes per stage up to 500, using an 8 m neighborhood for the waypoint graph. Time the resulting path with steering stops.|
|[AnytimePSRO](planners/AnytimePSRO)|×|Yes|Yes|Use 400 poses and a minimum interval of 0.001 s. Allow ten outer updates, retaining a completed incumbent during refinement.|
|[BOMP](planners/BOMP)|○|Yes|Yes|Warm-start both the trajectory and separation variables. Keep 31 pseudospectral nodes and interpolate to 400 uniformly timed obstacle checks.|
|[DFTPAV_Path](planners/DFTPAV_Path)|○|Yes|Yes|Reserve curvature with a factor of 0.85 and use feasibility and obstacle weights of 5,000,000 and 1,000,000. Export the path for common timing.|
|[DL_IAPS_PJSO](planners/DL_IAPS_PJSO)|○|Yes|Yes|Place guide samples at 0.05 m spacing, shrink colliding anchor regions by a factor of 0.9 and retain the piecewise-jerk speed solution.|
|[Eta3](planners/Eta3)|×|Yes|Yes|Fit the spline using 399 intervals and up to 600 iterations. Pass sampled curvature to the path timing stage.|
|[H_OBCA](planners/H_OBCA)|○|Yes|Yes|Use the buffered vehicle polygon with zero additional optimizer gap. Initialize the dual collision constraints along the guide.|
|[HyperplaneOCP](planners/HyperplaneOCP)|×|Yes|Yes|Initialize separating planes from adjacent vehicle footprints and obstacle edges. Use 399 intervals and a 90 s native solver CPU limit.|
|[IndirectOCP](planners/IndirectOCP)|○|Yes|Yes|Fix the initial steering angle to zero in the boundary-value problem and leave terminal steering free. Stretch the gear-run starting profile by 1.15 and use barrier parameters 0.1 and 0.003.|
|[KinoDeform](planners/KinoDeform)|×|No|Yes|Set tree propagation to 0.04, limit deformation to 15 s per configured solve and export the deformation mesh for checking.|
|[LIOM](planners/LIOM)|○|Yes|Yes|Use a 4 × 2 disc cover with fixed corridor boxes in each subproblem. Use a uniform gear-run seed, 0.1 m corridor expansion steps and up to 12 outer updates.|
|[PointPotentialOCP](planners/PointPotentialOCP)|○|Yes|Yes|Initialize the full IPOPT problem with the guide and use signed maximum potentials with a target of 1,200 obstacle samples.|
|[RITP](planners/RITP)|○|Yes|Yes|Fit separate forward and reverse segments with a maximum polynomial degree of 20. Retain the time law generated after the geometry update.|
|[SE2_NMPC](planners/SE2_NMPC)|○|Yes|Yes|Express the static maneuver at the rear axle with 399 intervals and wrapped heading differences. Check the endpoint gap before refinement.|
|[SLiFS](planners/SLiFS)|×|Yes|Yes|Use the 4 × 2 vehicle cover and 400 poses. Linearize obstacle constraints in the lifted model with up to 600 iterations.|
|[STC](planners/STC)|×|Yes|Yes|Fit corridors to a 4 × 2 vehicle cover, using 0.03 m expansion steps and a 3 m extent. Keep these corridors fixed during the solve.|
|[TDR_OBCA](planners/TDR_OBCA)|○|Yes|Yes|Use a strictly positive separation parameter of 0.000001 in the dual formulation with the common body allowance.|
|[TPCKC](planners/TPCKC)|○|Yes|Yes|Start each outer solve from the initial profile with the enlarged key-constraint set. Use up to 12 outer solves and a positive dual distance of 0.000001.|
|[TriangleArea](planners/TriangleArea)|○|Yes|Yes|Eliminate explicit corner variables, retain the native area margin of 0.01 and apply no additional distance margin beyond the buffered body.|
|[VPF](planners/VPF)|○|Yes|Yes|Start from a gear-run profile, impose the configured jerk limit of 20 and retain the corner connectors between consecutive protection frames.|
|[GuidanceRules](planners/GuidanceRules)|○|No|No|Fit the two reverse arcs to the requested heading with unequal arc angles. Retain the straight preparation move and the two-arc sequence.|
|[FeedbackParking](planners/FeedbackParking)|○|No|No|Express the four phases in the local aisle frame. Resample the returned gear runs at 0.001 m, retaining the native reversal points.|
|[NeuralFieldParking](planners/NeuralFieldParking)|○|No|No|Discretize heading into 36 bins, interpolate field values and cap propagation at 10,000 ticks. Prepare the neighborhood topology for each map.|
|[HOPE](planners/HOPE)|○|No|No|Use the released HOPE_SAC1.pt policy on the CPU. Convert each map to the policy frame with 10 m padding and cap the rollout at 2,000 steps.|

## How scoring works

### What counts as a solution

1. **Finish the solver stage within 100 s.** The planner must report a complete result that meets the applicable solver termination or progress criterion. A candidate left in memory after a failed solve cannot qualify on that basis alone. The [output adapter](scoring/ExportSceneReferences.m) reads the underlying solver flag when a wrapper combines convergence with a separate quality test. The trial record preserves both decisions.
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

A geometric path may start with a curved arc. The car starts with straight wheels and spends the required time steering before departure. For HA_CG and for time profiles generated from the shared circular search path, [the timing routine](+cp/GearRunTiming.m) groups consecutive arcs by travel direction. It averages steering over a 0.5 m window within each group, extending endpoint values at the ends. A forward and backward speed pass enforces acceleration, braking and steering-rate limits. Steering changes inside a group take place in motion. Reversals occur at rest, with time reserved for steering through a discontinuity. The original circular geometry remains the tracking target. The smoothed steering reference can differ from its curvature at a join, and the tracker measures the resulting motion.

The optimizer seed uses a uniform time grid and reserves at least two intervals per moving segment. The actual solver supplies its own time law when it returns a trajectory. Methods that use only the search geometry retain their own construction rules. The [case files](data/shared_seeds_1cm/f080) include the 400-point starting profiles.

### Cost of an accepted plan

**J = 100T + Smooth + Closed + Start + Goal + Track**. The components use seconds, metres and radians, with heading errors normalized by 1°. Planning latency appears only in the timing column.

| Column | Contribution to J | Measurement |
|---|---|---|
| 100T | 100 × T | Elapsed closed-loop simulation time to rest, in seconds. |
| Smooth | 1 × ∫(a² + v²ω²) dt + 1 × ∫φ² dt + 5 × N | All terms use **closed-loop** motion. The symbols denote acceleration a, speed v, steering rate ω and steering angle φ. N counts sign changes after excluding speeds below 0.01 m/s in magnitude. |
| Open | Eligibility check | Contact at any submitted pose excludes the plan. |
| Closed | **1,000 × q** | Fraction of executed frames in contact. |
| Start | 100 × [(Δx / 0.01)² + (Δy / 0.01)² + (Δθ / 1°)²] | Open-loop initial pose error. |
| Goal | Same formula at the target | Open-loop final pose error. |
| Track | 10,000 × (A + G) × (1 + 10,000 r²) | Discrepancy between planned and executed motion over the full horizon. |

**Tracking.** A sums the absolute triangle areas between corresponding path segments, so deviations on opposite sides cannot cancel. G is the time mean of squared position error plus (2.8 × wrapped heading error in radians)². Project the final executed pose onto the reference using that same pose distance. The last closest sample gives r, the fraction of planned distance still remaining. An early stop can therefore increase the tracking cost even on a straight path.

**Example.** In case 02, GuidanceRules made contact at 28 of 242 submitted poses. It therefore has no cost or loss. For a valid submission, 1% contact during execution adds 10 points. An open-loop error of 1 mm in a single position coordinate adds 1 point.

**Reference and loss.** Only trials with both contact counts zero can set the case reference R. We report the additive cost J and compute loss by adding the closed-loop contact charge C = 1000q to the positive part of the remaining cost above R. Equivalently, loss (%) = 100 × [max(0, J − C − R) + C] / R. This keeps the entire contact charge even if a shorter execution offsets it in the raw sum. The cost columns remain additive and a trial with contact cannot receive zero loss.

### Did the tracked vehicle reach the goal region?

The [goal check](scoring/goal_visit.py) inspects every executed frame, including frames before the last one. It records entry into the ±5 cm box around the target and separately checks whether the heading was also within 1° **in that same frame**. It records the first such time and the final errors. Entering the box alone does not establish a stationary finish.

| Closed-loop diagnostic | Valid plans meeting it |
|---|---:|
| Entered the position box at least once | 5,304 / 5,304 |
| Met position and heading together at least once | 5,300 / 5,304 |
| Met position and heading together in the final frame | 5,299 / 5,304 |

The [per-trial diagnostics](results/goal_visits.json) accompany the tracking penalty. The final pose test and the recorded absolute speed of at most 0.01 m/s refer to the same last frame.

### Timing and repeatability

**Planning.** Each attempt records **planning_s = seed_search_s + solver_stage_s**. The 100 s limit applies to the solver stage. An anytime solver targets the earlier of 100 s or twice the first-solution time. A solver overrun counts as unsuccessful and its measured time remains in the mean. Offline preparation, worker startup, policy loading, simulation and scoring are outside this clock. HJBA uses up to eight workers. HOPE runs inference on the CPU.

For the 22 planners marked in [Implementation adaptations](#implementation-adaptations), the shared hybrid A* search ran once per map. Each dependent attempt receives the full measured time for its map, including repeated trials and unsuccessful calls. A search run inside the timed call is already included. The [case files](data/shared_seeds_1cm/f080) store these values as **generation_wall_s**.

|Case|Search (s)|Case|Search (s)|Case|Search (s)|
|:---:|---:|:---:|---:|:---:|---:|
|01|1.0609908|05|0.5206321|09|23.0444110|
|02|14.8524622|06|6.6057552|10|15.7644798|
|03|0.1517057|07|0.0553527|11|0.7193972|
|04|0.0889655|08|0.3628574|12|12.1290863|

For example, the shared search for [case 09](#case-09) takes 23.044 s. Each dependent attempt carries that time once, even if its own solver finishes immediately. The combined planning time can exceed 100 s.

**Run conditions.** We reran all 22 search-dependent implementations and DPGrid under the current settings, using six concurrent single-threaded MATLAB workers. Tracking ran separately. For the other 20 implementations, unchanged planner outputs, measured times and execution records support recalculation of the eligibility checks, cost components and case references. Wall times are machine- and load-dependent.

**Execution.** Each valid result has an **execution_s** measured from the first to the last integrated vehicle state. **terminal_hold_s** identifies the part spent settling after the reference ends. **final_speed_mps** records the signed speed at completion. Only execution contributes to the duration term in the cost. The two time columns are reported independently.

The seed is `261210000 + 100 × case_id + trial`, with indices starting at one. Some repeats coincide when a random refinement stage is never reached. Each implementation uses the same [settings](protocol/selected_settings.json) across all cases. These settings were adapted on the twelve cases. The figures and scores describe this benchmark and the recorded implementations.

[Scoring code](scoring/local_tracking.py) · [Tracker weights](scoring/tracker_settings.json) · [Reference construction](evaluation/+cpe/MakeReference.m) · [Aggregation code](scoring/aggregate.py) · [Protocol details](scoring/README.md)

## Results by case

Each table covers all 43 planners. **Solved** counts valid runs. **Plan s** averages elapsed planning seconds across every run. **Execution s** averages simulated time to rest for valid runs. The six cost columns, **Cost** and **Loss %** average valid runs only. **Open rejects** counts trials rejected for submitted contact. A dash means no valid result. A reported zero is measured. A small nonzero number may use scientific notation.

Each reference below is an individual trial. A stochastic method can supply the lowest-cost trial while its average loss remains positive. The comparison uses full precision before rounding. The [workbook](results/CommonParking.xlsx?raw=true) includes the individual trials below each case table.

The footprints and signed speeds use **HA_CG, trial 1** throughout. The path length follows the submitted rear-axle polyline. The blue profile is the timed reference and the dashed orange profile is the simulated response.

[01](#case-01) · [02](#case-02) · [03](#case-03) · [04](#case-04) · [05](#case-05) · [06](#case-06) · [07](#case-07) · [08](#case-08) · [09](#case-09) · [10](#case-10) · [11](#case-11) · [12](#case-12)

### Case 01

**Parallel · open slot.** Two parked cars and a curb define a nominal 7.0 m parallel slot. The vehicle starts oblique to the curb.

![Case 01. HA_CG vehicle footprints and signed reference and tracked speeds.](figures/case-01.png)

**Best contact-free cost 1,102.001** · SE2_NMPC, trial 1.

|Planner|Solved|Success|Plan s|Execution s|100T|Smooth|Open rejects|Closed|Start|Goal|Track|Cost|Loss %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BiRRT_HC|30/30|100.0%|0.064|32.477|3,247.718|53.951|0|0|0|2.21e-23|11.670|3,313.339|200.67|
|BiRRT_HCR|30/30|100.0%|0.137|36.834|3,683.357|48.794|0|0|0|2.12e-23|4.586|3,736.737|239.09|
|CC_PRM|30/30|100.0%|0.229|39.963|3,996.307|49.481|0|0|0|4.60e-23|2.890|4,048.678|267.39|
|LamirauxSmooth|30/30|100.0%|2.342|182.247|18,224.748|346.046|0|0|0|1.89e-24|29.301|18,600.095|1,587.85|
|LaumondRS|30/30|100.0%|1.090|41.632|4,163.194|38.252|0|0|0|1.78e-23|0.968|4,202.414|281.34|
|RTR_TTS|26/30|86.7%|2.697|133.279|13,327.911|145.667|0|0|0|3.18e-22|2,937.328|16,410.906|1,389.19|
|Sinusoid_RTR|19/30|63.3%|2.863|99.324|9,932.386|201.379|0|0|6.54e-26|1.08e-25|56.735|10,190.500|824.73|
|BIAGT|1/1|100.0%|2.305|32.717|3,271.740|39.869|0|0|0|1.28e-24|1.382|3,312.991|200.63|
|BicchiTangents|0/1|0.0%|0.193|—|—|—|0|—|—|—|—|—|—|
|BL_Dijkstra|1/1|100.0%|33.136|87.510|8,751.043|69.953|0|0|0|1,301.474|6.908|10,129.379|819.18|
|CPRM|30/30|100.0%|17.764|37.422|3,742.214|42.045|0|0|0|2.04e-24|497.050|4,281.308|288.50|
|DPGrid|1/1|100.0%|30.403|19.322|1,932.155|25.980|0|0|9.87e-25|2.47e-25|91.723|2,049.857|86.01|
|GraphBellman|0/1|0.0%|23.522|—|—|—|0|—|—|—|—|—|—|
|HA_CG|1/1|100.0%|1.760|23.120|2,311.960|27.397|0|0|0|3.78e-12|57.192|2,396.548|117.47|
|HJBA|30/30|100.0%|0.352|29.904|2,990.430|36.239|0|0|0|5.07e-24|1.718|3,028.386|174.81|
|OSEHS|1/1|100.0%|17.521|25.709|2,570.943|31.108|0|0|0|1.43e-24|1.388|2,603.439|136.25|
|RRTStarConnect|30/30|100.0%|0.048|30.925|3,092.505|40.588|0|0|0|5.38e-24|2.154|3,135.246|184.50|
|SmoothBiRRT|29/30|96.7%|14.262|42.188|4,218.819|58.543|0|0|0|1.34e-23|8.017|4,285.379|288.87|
|TEB|30/30|100.0%|9.512|24.265|2,426.517|26.673|0|0|0|5.59e-24|57.424|2,510.615|127.82|
|WGRRT|30/30|100.0%|0.247|54.532|5,453.197|72.149|0|0|0|4.18e-24|2.344|5,527.690|401.60|
|AnytimePSRO|1/1|100.0%|3.516|12.662|1,266.245|22.234|0|0|0|0|156.389|1,444.869|31.11|
|BOMP|1/1|100.0%|7.792|16.271|1,627.069|17.990|0|0|0|0|34.762|1,679.821|52.43|
|DFTPAV_Path|1/1|100.0%|9.784|28.688|2,868.788|26.183|0|0|1.01e-27|4.01e-24|1.912|2,896.883|162.87|
|DL_IAPS_PJSO|1/1|100.0%|2.710|43.178|4,317.809|21.249|0|0|1.41e-23|1.47e-23|1.637|4,340.695|293.89|
|Eta3|1/1|100.0%|15.457|17.214|1,721.400|24.352|0|0|1.01e-27|9.99e-24|2.029|1,747.781|58.60|
|H_OBCA|1/1|100.0%|4.092|12.963|1,296.285|19.572|0|1.153|0|1.62e-26|1.747|1,318.757|19.67|
|HyperplaneOCP|1/1|100.0%|5.987|10.761|1,076.083|24.505|0|0|0|1.62e-26|7.645|1,108.232|0.57|
|IndirectOCP|1/1|100.0%|6.960|10.990|1,098.992|25.575|0|0|0|0|2.521|1,127.088|2.28|
|KinoDeform|29/30|96.7%|3.979|32.391|3,239.082|57.837|0|0|0|0|1.776|3,298.696|199.34|
|LIOM|1/1|100.0%|9.379|23.748|2,374.798|40.314|0|0|0|4.63e-13|95.383|2,510.495|127.81|
|PointPotentialOCP|1/1|100.0%|4.910|10.662|1,066.153|26.405|0|0|0|2.47e-25|28.112|1,120.670|1.69|
|RITP|1/1|100.0%|1.120|46.584|4,658.443|23.238|0|0|1.05e-24|5.13e-24|0.241|4,681.921|324.86|
|SE2_NMPC|1/1|100.0%|22.929|10.657|1,065.675|26.364|0|0|0|0|9.963|1,102.001|0|
|SLiFS|1/1|100.0%|7.422|29.374|2,937.364|25.315|0|0|0|5.59e-24|106.977|3,069.656|178.55|
|STC|1/1|100.0%|3.841|12.927|1,292.708|22.700|0|0|0|1.62e-26|122.452|1,437.860|30.48|
|TDR_OBCA|1/1|100.0%|15.614|17.463|1,746.292|27.595|0|0|0|1.22e-25|552.390|2,326.277|111.10|
|TPCKC|1/1|100.0%|23.578|10.722|1,072.153|26.093|0|0|0|0|377.322|1,475.568|33.90|
|TriangleArea|1/1|100.0%|2.772|11.532|1,153.200|32.122|0|0|0|0|288.752|1,474.075|33.76|
|VPF|1/1|100.0%|6.383|12.516|1,251.551|21.570|0|0|0|0|31.170|1,304.291|18.36|
|GuidanceRules|0/1|0.0%|0.221|—|—|—|1|—|—|—|—|—|—|
|FeedbackParking|1/1|100.0%|4.201|42.648|4,264.792|52.943|0|0|2.06e-25|4.05e-27|375.406|4,693.141|325.87|
|NeuralFieldParking|1/1|100.0%|8.092|25.765|2,576.464|31.141|0|0|0|2.10e-10|0.996|2,608.600|136.71|
|HOPE|30/30|100.0%|0.175|35.709|3,570.925|49.544|0|0|0|9.272|1.223|3,630.964|229.49|

[Case data](cases/Case01.mat) · [Plot data](figures/data/HA_CG_01_01.npz) · [Cost key](#cost-of-an-accepted-plan) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-02)

### Case 02

**Parallel · compact slot.** The start and goal match the first task. Shortening the nominal slot to 5.9 m reduces the space available for swinging the front end.

![Case 02. HA_CG vehicle footprints and signed reference and tracked speeds.](figures/case-02.png)

**Best contact-free cost 1,362.165** · HyperplaneOCP, trial 1.

|Planner|Solved|Success|Plan s|Execution s|100T|Smooth|Open rejects|Closed|Start|Goal|Track|Cost|Loss %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BiRRT_HC|30/30|100.0%|5.632|47.626|4,762.639|85.409|0|0.001|0|3.16e-23|10.727|4,858.777|256.70|
|BiRRT_HCR|10/30|33.3%|81.756|63.665|6,366.477|96.566|0|0|0|2.65e-23|7.139|6,470.183|374.99|
|CC_PRM|30/30|100.0%|15.257|91.868|9,186.808|171.103|0|0|0|0.021|4.594|9,362.526|587.33|
|LamirauxSmooth|30/30|100.0%|16.976|226.140|22,614.040|455.217|0|0|0|3.09e-24|33.734|23,102.992|1,596.05|
|LaumondRS|30/30|100.0%|14.906|36.060|3,605.953|41.909|0|0|0|6.26e-26|1.209|3,649.070|167.89|
|RTR_TTS|24/30|80.0%|2.918|324.522|32,452.220|247.117|0|0.057|0|1.35e-21|4,308.013|37,007.407|2,616.81|
|Sinusoid_RTR|13/30|43.3%|4.442|166.732|16,673.183|503.157|0|0|1.08e-25|4.00e-25|240.894|17,417.235|1,178.64|
|BIAGT|1/1|100.0%|1.487|56.908|5,690.789|76.361|0|0|0|6.02e-24|1.530|5,768.680|323.49|
|BicchiTangents|0/1|0.0%|0.159|—|—|—|0|—|—|—|—|—|—|
|BL_Dijkstra|0/1|0.0%|33.815|—|—|—|0|—|—|—|—|—|—|
|CPRM|22/30|73.3%|17.321|55.311|5,531.097|59.336|0|0|0|1.84e-24|187.255|5,777.688|324.15|
|DPGrid|0/1|0.0%|1.066|—|—|—|0|—|—|—|—|—|—|
|GraphBellman|0/1|0.0%|23.111|—|—|—|0|—|—|—|—|—|—|
|HA_CG|1/1|100.0%|15.504|26.258|2,625.801|34.701|0|0|0|1.92e-11|38.825|2,699.327|98.16|
|HJBA|30/30|100.0%|0.308|37.603|3,760.252|44.543|0|0|0|3.20e-24|1.826|3,806.621|179.45|
|OSEHS|1/1|100.0%|18.644|35.646|3,564.557|36.314|0|0|0|9.96e-26|1.189|3,602.060|164.44|
|RRTStarConnect|30/30|100.0%|3.547|38.819|3,881.915|49.003|0|0|0|4.56e-24|2.084|3,933.002|188.73|
|SmoothBiRRT|0/30|0.0%|97.038|—|—|—|0|—|—|—|—|—|—|
|TEB|30/30|100.0%|23.308|27.253|2,725.302|33.690|0|0|0|8.01e-25|49.704|2,808.696|106.19|
|WGRRT|27/30|90.0%|1.906|51.393|5,139.306|69.160|0|0|0|8.45e-23|2.062|5,210.528|282.52|
|AnytimePSRO|1/1|100.0%|19.745|15.011|1,501.091|26.156|0|0|0|0|153.514|1,680.761|23.39|
|BOMP|1/1|100.0%|25.691|17.672|1,767.232|23.721|0|1.184|0|0|68.542|1,860.679|36.60|
|DFTPAV_Path|1/1|100.0%|18.902|24.577|2,457.666|31.616|0|0|1.01e-27|6.90e-25|2.950|2,492.232|82.96|
|DL_IAPS_PJSO|1/1|100.0%|21.589|51.525|5,152.472|28.083|0|0|9.10e-25|2.97e-23|2.606|5,183.161|280.51|
|Eta3|1/1|100.0%|52.501|21.014|2,101.372|30.749|0|0|0|1.84e-23|1.874|2,133.995|56.66|
|H_OBCA|1/1|100.0%|17.961|14.837|1,483.670|20.091|0|1.276|0|0|1.916|1,506.953|10.63|
|HyperplaneOCP|1/1|100.0%|23.533|13.289|1,328.909|28.766|0|0|0|0|4.490|1,362.165|0|
|IndirectOCP|0/1|0.0%|30.476|—|—|—|0|—|—|—|—|—|—|
|KinoDeform|15/30|50.0%|34.387|38.799|3,879.940|78.329|0|0|0|0|1.835|3,960.103|190.72|
|LIOM|1/1|100.0%|25.316|27.169|2,716.896|37.580|0|0|0|1.34e-11|110.751|2,865.227|110.34|
|PointPotentialOCP|0/1|0.0%|49.149|—|—|—|1|—|—|—|—|—|—|
|RITP|1/1|100.0%|15.110|45.557|4,555.678|28.198|0|0|2.37e-24|2.19e-24|0.451|4,584.326|236.55|
|SE2_NMPC|0/1|0.0%|105.596|—|—|—|0|—|—|—|—|—|—|
|SLiFS|1/1|100.0%|18.973|32.473|3,247.256|42.645|0|0|0|8.01e-25|155.338|3,445.239|152.92|
|STC|1/1|100.0%|17.989|18.644|1,864.379|31.819|0|0|0|0|145.577|2,041.775|49.89|
|TDR_OBCA|1/1|100.0%|31.139|22.169|2,216.906|28.067|0|62.253|0|6.26e-21|359.419|2,666.644|95.77|
|TPCKC|0/1|0.0%|112.322|—|—|—|0|—|—|—|—|—|—|
|TriangleArea|1/1|100.0%|18.167|13.718|1,371.785|30.868|0|0|0|0|122.082|1,524.735|11.93|
|VPF|1/1|100.0%|17.659|15.375|1,537.540|26.224|0|0|0|0|9.993|1,573.757|15.53|
|GuidanceRules|0/1|0.0%|0.023|—|—|—|1|—|—|—|—|—|—|
|FeedbackParking|1/1|100.0%|3.774|43.075|4,307.497|52.165|0|0|2.06e-25|4.05e-27|338.179|4,697.840|244.88|
|NeuralFieldParking|1/1|100.0%|20.509|55.479|5,547.900|92.346|0|0|0|2.88e-11|1.241|5,641.486|314.16|
|HOPE|30/30|100.0%|0.384|77.147|7,714.716|152.104|0|0|0|43.564|1.977|7,912.362|480.87|

[Case data](cases/Case02.mat) · [Plot data](figures/data/HA_CG_02_01.npz) · [Cost key](#cost-of-an-accepted-plan) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-03)

### Case 03

**Perpendicular · skewed neighbors.** The two neighboring vehicles are skewed relative to the bay. The rear wall limits how far the vehicle can back in while straightening.

![Case 03. HA_CG vehicle footprints and signed reference and tracked speeds.](figures/case-03.png)

**Best contact-free cost 989.527** · IndirectOCP, trial 1.

|Planner|Solved|Success|Plan s|Execution s|100T|Smooth|Open rejects|Closed|Start|Goal|Track|Cost|Loss %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BiRRT_HC|30/30|100.0%|0.015|28.152|2,815.229|47.764|0|0|0|1.90e-23|10.509|2,873.502|190.39|
|BiRRT_HCR|30/30|100.0%|0.051|33.998|3,399.761|44.348|0|0|0|2.65e-23|3.496|3,447.604|248.41|
|CC_PRM|30/30|100.0%|0.068|27.967|2,796.711|32.746|0|0|0|3.25e-23|2.398|2,831.855|186.18|
|LamirauxSmooth|30/30|100.0%|0.453|69.176|6,917.580|131.950|0|0|0|7.31e-24|7.847|7,057.377|613.21|
|LaumondRS|30/30|100.0%|0.206|32.092|3,209.184|28.830|0|0|0|6.88e-24|1.831|3,239.846|227.41|
|RTR_TTS|30/30|100.0%|0.016|15.717|1,571.676|23.342|0|0|0|1.40e-22|26.214|1,621.233|63.84|
|Sinusoid_RTR|30/30|100.0%|0.596|49.723|4,972.284|69.334|0|0|0|8.17e-25|17.624|5,059.241|411.28|
|BIAGT|1/1|100.0%|0.033|34.988|3,498.766|40.877|0|0|0|6.43e-24|1.223|3,540.865|257.83|
|BicchiTangents|1/1|100.0%|0.172|15.153|1,515.299|17.805|0|0|0|4.68e-23|2.366|1,535.471|55.17|
|BL_Dijkstra|1/1|100.0%|10.423|121.146|12,114.614|89.739|0|0|0|1,620.667|14.580|13,839.599|1,298.61|
|CPRM|30/30|100.0%|10.231|45.134|4,513.368|47.904|0|0|0|1.96e-24|131.514|4,692.786|374.25|
|DPGrid|1/1|100.0%|2.678|16.378|1,637.777|19.062|0|0|1.34e-23|1.97e-26|62.148|1,718.987|73.72|
|GraphBellman|0/1|0.0%|18.277|—|—|—|0|—|—|—|—|—|—|
|HA_CG|1/1|100.0%|1.720|19.547|1,954.743|20.679|0|0|0|5.91e-12|51.094|2,026.515|104.80|
|HJBA|30/30|100.0%|0.187|26.257|2,625.695|31.817|0|0|0|4.99e-24|2.956|2,660.468|168.86|
|OSEHS|0/1|0.0%|97.031|—|—|—|0|—|—|—|—|—|—|
|RRTStarConnect|30/30|100.0%|0.017|25.698|2,569.820|28.092|0|0|0|2.73e-23|2.120|2,600.033|162.76|
|SmoothBiRRT|29/30|96.7%|9.732|40.863|4,086.310|50.504|0|0|0|6.88e-23|6.233|4,143.047|318.69|
|TEB|30/30|100.0%|8.801|20.674|2,067.384|20.561|0|0|0|1.62e-23|54.184|2,142.129|116.48|
|WGRRT|30/30|100.0%|2.207|43.386|4,338.628|49.744|0|0|0|4.26e-22|2.164|4,390.537|343.70|
|AnytimePSRO|1/1|100.0%|2.420|10.548|1,054.835|18.234|0|0|0|0|101.731|1,174.800|18.72|
|BOMP|1/1|100.0%|3.356|14.292|1,429.190|12.224|0|0|0|1.62e-26|18.501|1,459.915|47.54|
|DFTPAV_Path|1/1|100.0%|2.351|19.807|1,980.652|18.578|0|0|0|1.71e-23|6.911|2,006.141|102.74|
|DL_IAPS_PJSO|1/1|100.0%|5.237|35.824|3,582.425|12.360|0|0|5.49e-13|1.63e-23|1.069|3,595.855|263.39|
|Eta3|1/1|100.0%|9.049|12.001|1,200.064|17.600|0|0|0|4.41e-22|10.406|1,228.070|24.11|
|H_OBCA|1/1|100.0%|2.173|11.499|1,149.855|13.710|0|0|0|1.62e-26|1.479|1,165.044|17.74|
|HyperplaneOCP|1/1|100.0%|2.824|9.658|965.799|18.482|0|0|0|1.62e-26|34.082|1,018.362|2.91|
|IndirectOCP|1/1|100.0%|4.869|9.698|969.820|18.235|0|0|0|0|1.471|989.527|0|
|KinoDeform|30/30|100.0%|1.376|24.947|2,494.697|33.560|0|0|0|0|1.520|2,529.777|155.66|
|LIOM|1/1|100.0%|26.788|16.093|1,609.334|19.178|0|0|0|2.61e-12|90.390|1,718.903|73.71|
|PointPotentialOCP|1/1|100.0%|7.276|9.508|950.827|19.302|0|0|0|5.09e-25|42.096|1,012.225|2.29|
|RITP|1/1|100.0%|0.293|36.739|3,673.858|15.795|0|0|6.45e-24|1.68e-23|0.304|3,689.958|272.90|
|SE2_NMPC|1/1|100.0%|1.842|9.508|950.812|19.302|0|0|0|0|53.425|1,023.539|3.44|
|SLiFS|1/1|100.0%|9.534|18.687|1,868.684|14.583|0|0|0|1.62e-23|68.906|1,952.173|97.28|
|STC|1/1|100.0%|10.156|82.706|8,270.580|120.186|0|0|0|1.62e-26|571.620|8,962.387|805.72|
|TDR_OBCA|1/1|100.0%|3.614|14.382|1,438.154|18.307|0|0|0|1.62e-26|71.368|1,527.830|54.40|
|TPCKC|1/1|100.0%|4.018|9.521|952.118|19.318|0|0|0|0|563.471|1,534.907|55.12|
|TriangleArea|1/1|100.0%|2.409|10.262|1,026.187|25.215|0|0|0|0|104.984|1,156.386|16.86|
|VPF|1/1|100.0%|4.945|34.727|3,472.651|27.883|0|0|0|0|80.113|3,580.646|261.85|
|GuidanceRules|0/1|0.0%|0.004|—|—|—|0|—|—|—|—|—|—|
|FeedbackParking|1/1|100.0%|4.359|46.167|4,616.679|60.590|0|0|8.38e-25|0|3,171.750|7,849.019|693.21|
|NeuralFieldParking|1/1|100.0%|5.069|33.581|3,358.136|41.250|0|0|0|2.06e-19|0.569|3,399.956|243.59|
|HOPE|30/30|100.0%|0.193|19.942|1,994.170|28.563|0|0|0|18.692|2.857|2,044.282|106.59|

[Case data](cases/Case03.mat) · [Plot data](figures/data/HA_CG_03_01.npz) · [Cost key](#cost-of-an-accepted-plan) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-04)

### Case 04

**Angled · asymmetric mouth.** Two curbs bound an angled approach. The neighboring cars leave unequal clearance on the two sides of the entrance.

![Case 04. HA_CG vehicle footprints and signed reference and tracked speeds.](figures/case-04.png)

**Best contact-free cost 1,042.314** · IndirectOCP, trial 1.

|Planner|Solved|Success|Plan s|Execution s|100T|Smooth|Open rejects|Closed|Start|Goal|Track|Cost|Loss %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BiRRT_HC|30/30|100.0%|0.021|31.382|3,138.219|53.112|0|0|0|2.32e-23|9.199|3,200.530|207.06|
|BiRRT_HCR|30/30|100.0%|0.098|42.613|4,261.269|50.736|0|0|0|3.40e-23|3.772|4,315.777|314.06|
|CC_PRM|30/30|100.0%|0.143|36.926|3,692.626|41.744|0|0|0|7.69e-23|3.045|3,737.415|258.57|
|LamirauxSmooth|30/30|100.0%|0.744|157.253|15,725.252|316.273|0|0|2.53e-28|5.92e-24|11.076|16,052.601|1,440.09|
|LaumondRS|30/30|100.0%|0.118|24.443|2,444.253|26.269|0|0|0|9.48e-24|1.879|2,472.401|137.20|
|RTR_TTS|30/30|100.0%|0.034|14.339|1,433.902|18.587|0|0|0|1.32e-22|66.454|1,518.943|45.73|
|Sinusoid_RTR|30/30|100.0%|0.861|48.356|4,835.562|67.219|0|0|1.97e-25|1.97e-25|18.253|4,921.034|372.13|
|BIAGT|1/1|100.0%|0.083|50.613|5,061.251|59.820|0|0|0|4.34e-24|1.776|5,122.847|391.49|
|BicchiTangents|1/1|100.0%|0.167|21.911|2,191.075|24.567|0|0|0|3.89e-24|2.820|2,218.462|112.84|
|BL_Dijkstra|1/1|100.0%|8.753|97.375|9,737.469|78.037|0|0|0|216.195|13.017|10,044.718|863.69|
|CPRM|30/30|100.0%|9.909|44.673|4,467.345|49.250|0|5.207|0|3.77e-24|454.308|4,976.110|377.41|
|DPGrid|1/1|100.0%|4.696|17.043|1,704.340|19.313|0|0|7.89e-25|0|112.343|1,835.996|76.15|
|GraphBellman|0/1|0.0%|40.567|—|—|—|0|—|—|—|—|—|—|
|HA_CG|1/1|100.0%|1.982|19.703|1,970.271|21.548|0|0|0|4.08e-12|60.392|2,052.211|96.89|
|HJBA|30/30|100.0%|0.179|27.469|2,746.917|29.545|0|0|0|3.41e-24|2.375|2,778.837|166.60|
|OSEHS|1/1|100.0%|5.110|23.685|2,368.454|26.207|0|0|0|8.40e-24|2.514|2,397.175|129.99|
|RRTStarConnect|30/30|100.0%|0.029|37.317|3,731.734|42.762|0|0|0|9.45e-23|4.099|3,778.595|262.52|
|SmoothBiRRT|29/30|96.7%|21.305|54.386|5,438.563|64.180|0|0|0|7.68e-23|8.682|5,511.425|428.77|
|TEB|30/30|100.0%|10.647|21.030|2,102.982|21.543|0|0|0|4.21e-24|63.873|2,188.397|109.96|
|WGRRT|30/30|100.0%|2.085|58.476|5,847.650|74.549|0|0|0|6.93e-23|2.812|5,925.011|468.45|
|AnytimePSRO|1/1|100.0%|2.239|11.544|1,154.405|23.702|0|0|0|0|130.842|1,308.950|25.58|
|BOMP|1/1|100.0%|6.049|15.112|1,511.224|12.262|0|0|0|0|16.218|1,539.704|47.72|
|DFTPAV_Path|1/1|100.0%|7.294|17.371|1,737.082|19.428|0|0|2.53e-28|4.40e-24|1.789|1,758.299|68.69|
|DL_IAPS_PJSO|1/1|100.0%|6.703|36.203|3,620.341|14.021|0|0|2.05e-24|4.60e-24|1.361|3,635.723|248.81|
|Eta3|1/1|100.0%|12.955|15.094|1,509.365|18.651|0|0|2.53e-28|3.64e-21|1.524|1,529.540|46.74|
|H_OBCA|1/1|100.0%|2.941|12.129|1,212.902|14.222|0|0|0|1.62e-26|1.580|1,228.703|17.88|
|HyperplaneOCP|1/1|100.0%|4.363|10.267|1,026.661|19.814|0|0|0|1.62e-26|33.757|1,080.232|3.64|
|IndirectOCP|1/1|100.0%|5.283|10.204|1,020.361|20.186|0|0|0|0|1.767|1,042.314|0|
|KinoDeform|30/30|100.0%|2.199|27.468|2,746.840|32.211|0|0|0|0|1.978|2,781.029|166.81|
|LIOM|1/1|100.0%|11.342|20.711|2,071.059|20.513|0|0|0|1.05e-14|87.143|2,178.715|109.03|
|PointPotentialOCP|1/1|100.0%|83.093|23.370|2,337.013|47.906|0|0|0|6.16e-26|548.950|2,933.869|181.48|
|RITP|1/1|100.0%|1.877|43.766|4,376.644|18.667|0|0|4.16e-24|9.00e-24|0.255|4,395.566|321.71|
|SE2_NMPC|1/1|100.0%|17.658|10.094|1,009.426|21.149|0|0|0|0|83.271|1,113.846|6.86|
|SLiFS|1/1|100.0%|7.649|26.660|2,665.979|9.775|0|0|0|4.21e-24|75.994|2,751.748|164.00|
|STC|1/1|100.0%|2.258|13.043|1,304.283|31.985|0|0|0|1.62e-26|222.597|1,558.865|49.56|
|TDR_OBCA|1/1|100.0%|2.661|14.619|1,461.899|21.344|0|0.954|0|1.62e-26|166.089|1,650.286|58.33|
|TPCKC|1/1|100.0%|69.684|10.120|1,012.031|20.882|0|0|0|0|298.292|1,331.205|27.72|
|TriangleArea|1/1|100.0%|3.798|12.012|1,201.163|24.299|0|0|0|0|134.498|1,359.960|30.48|
|VPF|1/1|100.0%|1.131|10.714|1,071.429|17.039|0|0|0|0|62.055|1,150.523|10.38|
|GuidanceRules|1/1|100.0%|0.011|16.597|1,659.732|20.408|0|0|0|4.93e-25|8.682|1,688.822|62.03|
|FeedbackParking|1/1|100.0%|6.000|84.830|8,483.048|133.100|0|0|1.01e-27|0|787.790|9,403.939|802.22|
|NeuralFieldParking|1/1|100.0%|6.193|38.718|3,871.779|44.990|0|0|0|1.92e-18|1.617|3,918.386|275.93|
|HOPE|29/30|96.7%|1.196|43.447|4,344.694|60.632|0|0|0|3.43e-08|4.060|4,409.386|323.04|

[Case data](cases/Case04.mat) · [Plot data](figures/data/HA_CG_04_01.npz) · [Cost key](#cost-of-an-accepted-plan) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-05)

### Case 05

**Irregular · four-car pocket.** Four parked vehicles form an irregular pocket. The planner must find a way into the opening while reserving room to align the body.

![Case 05. HA_CG vehicle footprints and signed reference and tracked speeds.](figures/case-05.png)

**Best contact-free cost 973.970** · IndirectOCP, trial 1.

|Planner|Solved|Success|Plan s|Execution s|100T|Smooth|Open rejects|Closed|Start|Goal|Track|Cost|Loss %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BiRRT_HC|30/30|100.0%|0.020|27.194|2,719.411|42.751|0|0|0|3.74e-23|8.664|2,770.826|184.49|
|BiRRT_HCR|30/30|100.0%|0.076|38.025|3,802.460|47.947|0|0|0|3.56e-23|4.042|3,854.449|295.75|
|CC_PRM|30/30|100.0%|0.326|39.349|3,934.862|49.810|0|0|0|8.82e-23|2.784|3,987.456|309.40|
|LamirauxSmooth|30/30|100.0%|1.038|115.079|11,507.926|223.671|0|0|0|3.02e-24|13.744|11,745.341|1,105.92|
|LaumondRS|30/30|100.0%|0.551|32.335|3,233.543|30.167|0|0|0|6.52e-24|0.972|3,264.682|235.19|
|RTR_TTS|27/30|90.0%|2.102|234.864|23,486.425|206.318|0|0|0|1.59e-20|1,506.591|25,199.335|2,487.28|
|Sinusoid_RTR|8/30|26.7%|5.120|123.987|12,398.736|333.628|0|0|2.53e-28|6.39e-25|170.107|12,902.471|1,224.73|
|BIAGT|1/1|100.0%|0.026|47.978|4,797.825|49.287|0|0|0|1.54e-24|1.247|4,848.359|397.79|
|BicchiTangents|1/1|100.0%|0.171|22.032|2,203.230|33.718|0|0|0|1.58e-23|0.524|2,237.472|129.73|
|BL_Dijkstra|1/1|100.0%|17.717|32.507|3,250.739|30.619|0|0|0|2,452.527|1.813|5,735.698|488.90|
|CPRM|27/30|90.0%|16.392|39.578|3,957.773|37.551|0|0|0|1.05e-24|211.584|4,206.909|331.93|
|DPGrid|1/1|100.0%|86.435|25.324|2,532.382|24.303|0|0|3.96e-24|1.97e-26|61.076|2,617.761|168.77|
|GraphBellman|0/1|0.0%|33.461|—|—|—|0|—|—|—|—|—|—|
|HA_CG|1/1|100.0%|2.269|22.512|2,251.204|21.876|0|0|0|3.51e-13|68.944|2,342.023|140.46|
|HJBA|30/30|100.0%|0.189|29.461|2,946.088|35.083|0|0|0|3.77e-24|2.134|2,983.304|206.30|
|OSEHS|1/1|100.0%|0.099|19.751|1,975.144|22.531|0|0|0|6.73e-24|1.384|1,999.060|105.25|
|RRTStarConnect|30/30|100.0%|0.035|28.742|2,874.229|34.939|0|0|0|1.58e-22|2.784|2,911.951|198.98|
|SmoothBiRRT|17/30|56.7%|56.871|39.186|3,918.588|45.081|0|0|0|5.26e-22|5.202|3,968.871|307.49|
|TEB|30/30|100.0%|11.002|23.465|2,346.530|20.886|0|0|0|9.04e-25|63.917|2,431.334|149.63|
|WGRRT|30/30|100.0%|2.660|50.909|5,090.850|64.297|0|0|0|1.89e-22|1.812|5,156.959|429.48|
|AnytimePSRO|1/1|100.0%|2.912|16.508|1,650.797|10.444|0|0|0|0|77.265|1,738.506|78.50|
|BOMP|1/1|100.0%|13.973|14.290|1,429.047|11.598|0|0|0|1.01e-27|22.699|1,463.344|50.25|
|DFTPAV_Path|0/1|0.0%|8.545|—|—|—|0|—|—|—|—|—|—|
|DL_IAPS_PJSO|1/1|100.0%|3.843|31.247|3,124.691|12.909|0|0|5.90e-22|1.35e-24|1.170|3,138.769|222.27|
|Eta3|1/1|100.0%|5.917|11.250|1,125.044|17.086|0|0|0|2.86e-20|4.238|1,146.368|17.70|
|H_OBCA|1/1|100.0%|4.769|11.086|1,108.553|13.999|0|0|0|4.05e-27|1.346|1,123.898|15.39|
|HyperplaneOCP|1/1|100.0%|3.273|9.325|932.512|18.510|0|0|0|4.05e-27|38.555|989.576|1.60|
|IndirectOCP|1/1|100.0%|7.523|9.545|954.476|17.963|0|0|0|0|1.530|973.970|0|
|KinoDeform|29/30|96.7%|4.049|27.590|2,759.035|42.380|0|0|0|0|1.723|2,803.138|187.81|
|LIOM|1/1|100.0%|15.475|27.591|2,759.143|30.685|0|0|0|2.33e-13|142.559|2,932.387|201.08|
|PointPotentialOCP|0/1|0.0%|99.590|—|—|—|0|—|—|—|—|—|—|
|RITP|1/1|100.0%|0.668|24.700|2,470.039|11.728|0|0|3.96e-24|6.73e-24|0.724|2,482.491|154.88|
|SE2_NMPC|1/1|100.0%|16.485|9.193|919.350|19.136|0|0|0|0|145.092|1,083.578|11.25|
|SLiFS|1/1|100.0%|8.916|28.398|2,839.848|21.726|0|0|0|9.04e-25|125.205|2,986.780|206.66|
|STC|1/1|100.0%|3.014|24.524|2,452.356|31.035|0|0|0|4.05e-27|167.877|2,651.268|172.21|
|TDR_OBCA|1/1|100.0%|2.124|15.688|1,568.766|19.490|0|0|0|4.05e-27|131.734|1,719.991|76.60|
|TPCKC|1/1|100.0%|4.639|9.202|920.201|19.084|0|0|0|0|1,009.891|1,949.176|100.13|
|TriangleArea|1/1|100.0%|3.459|10.531|1,053.139|20.758|0|0|0|0|108.862|1,182.759|21.44|
|VPF|1/1|100.0%|2.693|10.330|1,033.019|17.220|0|0|0|0|11.761|1,062.000|9.04|
|GuidanceRules|0/1|0.0%|0.037|—|—|—|1|—|—|—|—|—|—|
|FeedbackParking|0/1|0.0%|3.730|—|—|—|0|—|—|—|—|—|—|
|NeuralFieldParking|1/1|100.0%|6.581|38.214|3,821.422|34.035|0|0|0|8.72e-12|0.828|3,856.285|295.93|
|HOPE|30/30|100.0%|0.176|25.013|2,501.258|31.707|0|0|0|3.692|1.104|2,537.762|160.56|

[Case data](cases/Case05.mat) · [Plot data](figures/data/HA_CG_05_01.npz) · [Cost key](#cost-of-an-accepted-plan) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-06)

### Case 06

**Twin pillars · staggered bay entrance.** Two staggered pillars constrain the entrance between parked cars. The vehicle must clear both pillars before it settles against the back wall.

![Case 06. HA_CG vehicle footprints and signed reference and tracked speeds.](figures/case-06.png)

**Best contact-free cost 1,077.412** · HyperplaneOCP, trial 1.

|Planner|Solved|Success|Plan s|Execution s|100T|Smooth|Open rejects|Closed|Start|Goal|Track|Cost|Loss %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BiRRT_HC|29/30|96.7%|0.028|35.755|3,575.484|61.171|1|0|0|2.43e-23|12.250|3,648.905|238.67|
|BiRRT_HCR|30/30|100.0%|0.079|42.098|4,209.832|57.043|0|0|0|3.12e-23|4.972|4,271.847|296.49|
|CC_PRM|30/30|100.0%|0.137|36.497|3,649.734|45.867|0|0|0|5.55e-23|3.603|3,699.203|243.34|
|LamirauxSmooth|30/30|100.0%|7.281|144.661|14,466.096|281.121|0|0|0|1.36e-24|10.870|14,758.088|1,269.77|
|LaumondRS|30/30|100.0%|6.664|44.793|4,479.350|40.514|0|0|0|8.56e-24|2.025|4,521.889|319.70|
|RTR_TTS|30/30|100.0%|0.026|17.546|1,754.562|28.884|0|0|0|8.29e-23|32.498|1,815.943|68.55|
|Sinusoid_RTR|13/30|43.3%|3.979|89.840|8,983.993|137.983|0|0|1.60e-26|6.15e-24|33.919|9,155.895|749.80|
|BIAGT|1/1|100.0%|0.447|58.156|5,815.642|54.908|0|0|0|3.11e-25|1.787|5,872.337|445.04|
|BicchiTangents|1/1|100.0%|0.194|22.954|2,295.434|25.203|0|0|0|6.27e-24|3.822|2,324.459|115.74|
|BL_Dijkstra|1/1|100.0%|18.614|48.422|4,842.178|38.297|0|0|0|2,682.266|2.021|7,564.762|602.12|
|CPRM|30/30|100.0%|10.789|50.870|5,086.995|51.412|0|0|0|2.10e-24|207.949|5,346.357|396.22|
|DPGrid|1/1|100.0%|10.812|22.179|2,217.870|25.388|0|0|1.58e-24|1.97e-24|102.095|2,345.353|117.68|
|GraphBellman|1/1|100.0%|22.179|41.922|4,192.227|37.751|0|0|0|2,178.281|1.564|6,409.823|494.93|
|HA_CG|1/1|100.0%|7.200|29.430|2,942.970|29.818|0|0|0|8.55e-13|108.391|3,081.179|185.98|
|HJBA|30/30|100.0%|0.270|31.247|3,124.712|38.738|0|0|0|6.41e-24|3.371|3,166.820|193.93|
|OSEHS|0/1|0.0%|97.021|—|—|—|0|—|—|—|—|—|—|
|RRTStarConnect|30/30|100.0%|0.043|37.734|3,773.435|46.599|0|0|0|2.29e-23|3.274|3,823.307|254.86|
|SmoothBiRRT|24/30|80.0%|42.883|39.182|3,918.211|45.894|0|0|0|4.36e-22|5.287|3,969.392|268.42|
|TEB|30/30|100.0%|19.113|30.163|3,016.295|28.236|0|0|0|4.79e-23|107.168|3,151.700|192.52|
|WGRRT|30/30|100.0%|2.584|57.019|5,701.852|61.604|0|0|0|2.13e-22|2.872|5,766.328|435.20|
|AnytimePSRO|1/1|100.0%|9.561|14.297|1,429.740|15.186|0|0|0|0|96.896|1,541.822|43.10|
|BOMP|0/1|0.0%|40.407|—|—|—|0|—|—|—|—|—|—|
|DFTPAV_Path|0/1|0.0%|15.247|—|—|—|0|—|—|—|—|—|—|
|DL_IAPS_PJSO|1/1|100.0%|7.377|46.004|4,600.411|17.628|0|0|2.88e-21|4.79e-23|2.075|4,620.114|328.82|
|Eta3|1/1|100.0%|27.192|13.467|1,346.739|23.777|0|0|6.32e-27|4.35e-21|4.017|1,374.533|27.58|
|H_OBCA|1/1|100.0%|21.831|12.213|1,221.312|14.134|0|0|0|1.62e-26|1.666|1,237.112|14.82|
|HyperplaneOCP|1/1|100.0%|26.797|10.430|1,043.025|18.755|0|0|0|1.62e-26|15.632|1,077.412|0|
|IndirectOCP|0/1|0.0%|22.559|—|—|—|0|—|—|—|—|—|—|
|KinoDeform|30/30|100.0%|3.854|35.723|3,572.293|47.745|0|0|0|0|2.332|3,622.370|236.21|
|LIOM|1/1|100.0%|15.124|30.028|3,002.760|27.704|0|0|0|5.89e-14|134.464|3,164.929|193.75|
|PointPotentialOCP|1/1|100.0%|19.178|10.291|1,029.088|20.448|0|0|0|9.86e-26|41.608|1,091.143|1.27|
|RITP|1/1|100.0%|6.827|32.809|3,280.930|18.466|0|0|1.01e-24|5.42e-23|0.822|3,300.218|206.31|
|SE2_NMPC|1/1|100.0%|21.963|10.289|1,028.948|20.527|0|0|0|0|46.273|1,095.748|1.70|
|SLiFS|1/1|100.0%|22.174|35.358|3,535.824|21.873|0|0|0|4.79e-23|237.994|3,795.692|252.30|
|STC|1/1|100.0%|9.084|20.084|2,008.369|33.066|0|0|0|1.62e-26|187.558|2,228.994|106.88|
|TDR_OBCA|1/1|100.0%|20.876|20.853|2,085.338|19.315|0|0|0|1.62e-26|127.180|2,231.834|107.15|
|TPCKC|1/1|100.0%|75.597|10.316|1,031.647|19.052|0|0|0|0|185.310|1,236.008|14.72|
|TriangleArea|1/1|100.0%|15.720|12.874|1,287.435|29.098|0|0|0|0|132.999|1,449.531|34.54|
|VPF|1/1|100.0%|23.395|40.364|4,036.424|14.886|0|0|0|0|61.070|4,112.380|281.69|
|GuidanceRules|0/1|0.0%|0.002|—|—|—|0|—|—|—|—|—|—|
|FeedbackParking|0/1|0.0%|7.971|—|—|—|0|—|—|—|—|—|—|
|NeuralFieldParking|1/1|100.0%|5.185|37.827|3,782.745|44.112|0|0|0|1.08e-17|1.667|3,828.524|255.34|
|HOPE|30/30|100.0%|0.246|30.314|3,031.387|42.111|0|0|0|6.347|1.649|3,081.494|186.01|

[Case data](cases/Case06.mat) · [Plot data](figures/data/HA_CG_06_01.npz) · [Cost key](#cost-of-an-accepted-plan) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-07)

### Case 07

**End bay · wall and side row.** A wall and a row of vehicles border an end bay. This local layout retains five parked vehicles and one wall from TPCAP case 17.

![Case 07. HA_CG vehicle footprints and signed reference and tracked speeds.](figures/case-07.png)

**Best contact-free cost 906.390** · IndirectOCP, trial 1.

|Planner|Solved|Success|Plan s|Execution s|100T|Smooth|Open rejects|Closed|Start|Goal|Track|Cost|Loss %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BiRRT_HC|30/30|100.0%|0.009|13.749|1,374.877|22.632|0|0|0|1.64e-24|2.894|1,400.404|54.50|
|BiRRT_HCR|30/30|100.0%|0.178|42.121|4,212.059|55.298|0|0|0|5.85e-07|4.283|4,271.640|371.28|
|CC_PRM|30/30|100.0%|0.097|26.152|2,615.239|32.280|0|0|0|0.010|1.674|2,649.203|192.28|
|LamirauxSmooth|30/30|100.0%|0.565|97.911|9,791.069|189.317|0|0|0|3.74e-24|6.541|9,986.928|1,001.84|
|LaumondRS|30/30|100.0%|0.079|18.023|1,802.275|20.390|0|0|0|1.25e-24|4.660|1,827.325|101.60|
|RTR_TTS|30/30|100.0%|0.018|27.436|2,743.632|28.937|0|0|0|8.31e-22|121.030|2,893.598|219.24|
|Sinusoid_RTR|30/30|100.0%|1.047|62.630|6,263.042|91.494|0|0|0|5.11e-25|23.897|6,378.432|603.72|
|BIAGT|1/1|100.0%|0.017|28.943|2,894.269|36.078|0|0|0|4.98e-23|1.381|2,931.728|223.45|
|BicchiTangents|1/1|100.0%|0.179|20.586|2,058.560|27.575|0|0|0|1.12e-23|2.749|2,088.884|130.46|
|BL_Dijkstra|1/1|100.0%|25.113|236.173|23,617.336|165.485|0|0|0|241.293|8.258|24,032.372|2,551.44|
|CPRM|30/30|100.0%|12.394|19.285|1,928.481|20.778|0|0|0|7.72e-24|852.634|2,801.893|209.13|
|DPGrid|1/1|100.0%|5.887|23.465|2,346.474|31.039|0|0|3.18e-24|1.97e-26|163.566|2,541.079|180.35|
|GraphBellman|0/1|0.0%|26.399|—|—|—|0|—|—|—|—|—|—|
|HA_CG|1/1|100.0%|0.642|15.184|1,518.420|17.754|0|0|0|1.94e-12|24.615|1,560.790|72.20|
|HJBA|30/30|100.0%|0.179|28.093|2,809.323|36.130|0|0|0|8.59e-24|2.780|2,848.233|214.24|
|OSEHS|1/1|100.0%|0.277|26.893|2,689.346|36.269|0|0|0|2.58e-24|2.401|2,728.016|200.98|
|RRTStarConnect|30/30|100.0%|0.040|30.461|3,046.062|40.453|0|0|0|1.10e-23|3.586|3,090.102|240.92|
|SmoothBiRRT|27/30|90.0%|36.560|53.016|5,301.554|62.385|0|0|0|1.96e-23|8.900|5,372.838|492.77|
|TEB|30/30|100.0%|15.761|16.316|1,631.624|17.466|0|0|0|5.76e-24|18.827|1,667.916|84.02|
|WGRRT|30/30|100.0%|2.731|43.046|4,304.572|52.512|0|0|0|5.10e-23|3.424|4,360.508|381.09|
|AnytimePSRO|1/1|100.0%|3.501|8.816|881.581|16.270|0|0|0|0|60.308|958.159|5.71|
|BOMP|1/1|100.0%|5.775|13.379|1,337.883|11.563|0|0|0|1.62e-26|7.247|1,356.693|49.68|
|DFTPAV_Path|1/1|100.0%|10.728|17.123|1,712.256|17.045|0|0|0|5.58e-24|14.552|1,743.853|92.40|
|DL_IAPS_PJSO|1/1|100.0%|29.703|33.546|3,354.610|12.495|0|0|4.38e-23|5.76e-24|0.913|3,368.018|271.59|
|Eta3|1/1|100.0%|9.996|11.946|1,194.649|15.862|0|0|0|1.10e-20|2.821|1,213.333|33.86|
|H_OBCA|1/1|100.0%|3.556|10.675|1,067.496|12.057|0|0|0|1.62e-26|1.279|1,080.833|19.25|
|HyperplaneOCP|1/1|100.0%|6.273|8.782|878.213|16.313|0|0|0|1.62e-26|31.225|925.751|2.14|
|IndirectOCP|1/1|100.0%|4.370|8.882|888.219|16.499|0|0|0|0|1.671|906.390|0|
|KinoDeform|30/30|100.0%|2.886|32.004|3,200.370|47.074|0|0|0|6.56e-28|2.265|3,249.709|258.53|
|LIOM|1/1|100.0%|57.707|19.471|1,947.121|38.680|0|0|0|0.011|73.367|2,059.178|127.18|
|PointPotentialOCP|1/1|100.0%|1.851|8.947|894.714|21.821|0|0|0|3.17e-24|81.109|997.644|10.07|
|RITP|1/1|100.0%|0.091|20.719|2,071.873|11.537|0|0|1.37e-24|5.80e-24|0.611|2,084.022|129.93|
|SE2_NMPC|1/1|100.0%|4.560|8.947|894.700|21.831|0|0|0|0|71.339|987.871|8.99|
|SLiFS|1/1|100.0%|11.701|27.342|2,734.179|32.033|0|0|0|5.76e-24|125.973|2,892.185|219.09|
|STC|1/1|100.0%|3.064|15.684|1,568.413|29.953|0|0|0|1.62e-26|110.239|1,708.605|88.51|
|TDR_OBCA|1/1|100.0%|23.555|13.738|1,373.826|24.124|0|0|0|1.10e-19|198.978|1,596.927|76.19|
|TPCKC|1/1|100.0%|4.239|8.651|865.130|16.781|0|0|0|0|807.254|1,689.165|86.36|
|TriangleArea|1/1|100.0%|1.668|9.286|928.562|15.240|0|0|0|0|66.473|1,010.275|11.46|
|VPF|1/1|100.0%|7.517|10.609|1,060.860|13.694|0|0|0|0|10.517|1,085.071|19.71|
|GuidanceRules|0/1|0.0%|0.002|—|—|—|0|—|—|—|—|—|—|
|FeedbackParking|0/1|0.0%|0.043|—|—|—|0|—|—|—|—|—|—|
|NeuralFieldParking|1/1|100.0%|5.276|29.123|2,912.326|36.538|0|0|0|5.06e-13|2.870|2,951.735|225.66|
|HOPE|29/30|96.7%|1.255|28.881|2,888.149|46.189|0|0.012|0|16.316|3.905|2,954.571|225.97|

[Case data](cases/Case07.mat) · [Plot data](figures/data/HA_CG_07_01.npz) · [Cost key](#cost-of-an-accepted-plan) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-08)

### Case 08

**Post enclosure · protected parking pocket.** Six separate posts surround the pocket. The gaps remain open, so the path of a vehicle corner matters as much as the rear-axle path.

![Case 08. HA_CG vehicle footprints and signed reference and tracked speeds.](figures/case-08.png)

**Best contact-free cost 1,315.900** · HyperplaneOCP, trial 1.

|Planner|Solved|Success|Plan s|Execution s|100T|Smooth|Open rejects|Closed|Start|Goal|Track|Cost|Loss %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BiRRT_HC|30/30|100.0%|0.017|31.998|3,199.813|52.707|0|0|0|2.02e-23|9.137|3,261.657|147.87|
|BiRRT_HCR|30/30|100.0%|0.055|44.238|4,423.840|60.008|0|0|0|3.43e-23|5.083|4,488.931|241.13|
|CC_PRM|30/30|100.0%|0.099|36.594|3,659.434|47.812|0|0|0|4.36e-23|2.945|3,710.190|181.95|
|LamirauxSmooth|30/30|100.0%|0.739|84.045|8,404.475|150.025|0|0|0|2.23e-23|17.321|8,571.822|551.40|
|LaumondRS|30/30|100.0%|0.393|25.966|2,596.594|31.378|0|0|0|1.05e-23|1.941|2,629.912|99.86|
|RTR_TTS|30/30|100.0%|0.041|39.125|3,912.521|19.427|0|0|0|8.37e-22|54.550|3,986.498|202.95|
|Sinusoid_RTR|6/30|20.0%|2.111|100.215|10,021.494|172.659|0|0|5.00e-26|4.64e-25|45.111|10,239.264|678.12|
|BIAGT|0/1|0.0%|97.059|—|—|—|0|—|—|—|—|—|—|
|BicchiTangents|1/1|100.0%|0.190|28.478|2,847.819|34.561|0|0|0|1.27e-23|2.516|2,884.897|119.23|
|BL_Dijkstra|1/1|100.0%|12.509|103.439|10,343.867|85.291|0|0|0|1,080.012|14.880|11,524.051|775.75|
|CPRM|30/30|100.0%|8.883|63.010|6,301.031|66.282|0|0|0|1.30e-24|254.322|6,621.635|403.20|
|DPGrid|1/1|100.0%|75.053|29.728|2,972.751|41.131|0|0|1.79e-24|4.66e-24|177.106|3,190.988|142.49|
|GraphBellman|0/1|0.0%|18.130|—|—|—|0|—|—|—|—|—|—|
|HA_CG|1/1|100.0%|2.462|23.984|2,398.404|36.144|0|0|0|1.35e-10|52.277|2,486.825|88.98|
|HJBA|30/30|100.0%|0.369|41.388|4,138.795|51.431|0|0|0|5.03e-24|2.343|4,192.569|218.61|
|OSEHS|1/1|100.0%|11.883|28.664|2,866.419|34.486|0|0|0|2.35e-24|2.342|2,903.248|120.63|
|RRTStarConnect|30/30|100.0%|0.053|35.174|3,517.432|50.550|0|0|0|8.13e-24|3.614|3,571.596|171.42|
|SmoothBiRRT|30/30|100.0%|9.359|42.553|4,255.256|58.169|0|0|0|1.30e-23|7.472|4,320.898|228.36|
|TEB|30/30|100.0%|15.449|25.377|2,537.719|36.115|0|0|0|6.87e-24|58.984|2,632.819|100.08|
|WGRRT|30/30|100.0%|0.116|45.018|4,501.786|60.206|0|0|0|7.02e-24|3.534|4,565.527|246.95|
|AnytimePSRO|1/1|100.0%|5.880|15.896|1,589.614|27.351|0|0|0|0|185.096|1,802.061|36.95|
|BOMP|1/1|100.0%|5.863|18.681|1,868.119|24.655|0|0|0|0|61.012|1,953.786|48.48|
|DFTPAV_Path|1/1|100.0%|13.595|45.084|4,508.359|36.681|0|0|0|6.50e-24|11.313|4,556.353|246.25|
|DL_IAPS_PJSO|1/1|100.0%|1.331|50.561|5,056.060|28.172|0|0|1.18e-23|7.12e-24|4.869|5,089.102|286.74|
|Eta3|0/1|0.0%|67.407|—|—|—|0|—|—|—|—|—|—|
|H_OBCA|1/1|100.0%|8.799|15.767|1,576.726|20.607|0|1.453|0|9.10e-27|8.267|1,607.054|22.13|
|HyperplaneOCP|1/1|100.0%|18.186|12.640|1,264.016|31.819|0|0|0|9.10e-27|20.065|1,315.900|0|
|IndirectOCP|1/1|100.0%|5.054|13.152|1,315.233|33.240|0|0|0|0|3.443|1,351.916|2.74|
|KinoDeform|29/30|96.7%|3.965|42.438|4,243.830|68.984|0|0|0|0|2.362|4,315.176|227.93|
|LIOM|1/1|100.0%|8.684|25.199|2,519.912|35.331|0|0|0|3.36e-13|127.996|2,683.240|103.91|
|PointPotentialOCP|1/1|100.0%|4.978|14.378|1,437.761|29.369|0|1.732|0|1.68e-24|2.772|1,471.635|11.83|
|RITP|1/1|100.0%|0.548|49.027|4,902.712|29.596|0|0|1.82e-24|6.98e-24|0.421|4,932.729|274.86|
|SE2_NMPC|1/1|100.0%|44.374|12.669|1,266.858|37.931|0|0|0|0|104.468|1,409.257|7.09|
|SLiFS|1/1|100.0%|4.664|30.411|3,041.117|23.665|0|0|0|6.87e-24|139.916|3,204.697|143.54|
|STC|1/1|100.0%|4.472|14.677|1,467.682|34.599|0|0|0|9.10e-27|518.331|2,020.612|53.55|
|TDR_OBCA|1/1|100.0%|14.425|23.897|2,389.715|27.367|0|0|0|9.10e-27|891.203|3,308.285|151.41|
|TPCKC|1/1|100.0%|42.085|13.098|1,309.775|37.869|0|0|0|0|3,060.695|4,408.338|235.01|
|TriangleArea|1/1|100.0%|4.328|13.841|1,384.108|33.127|0|0|0|0|139.708|1,556.942|18.32|
|VPF|1/1|100.0%|6.174|19.302|1,930.210|24.660|0|0|0|0|512.351|2,467.221|87.49|
|GuidanceRules|0/1|0.0%|0.021|—|—|—|1|—|—|—|—|—|—|
|FeedbackParking|0/1|0.0%|12.986|—|—|—|0|—|—|—|—|—|—|
|NeuralFieldParking|1/1|100.0%|3.138|30.217|3,021.725|35.426|0|0|0|5.27e-21|1.337|3,058.489|132.43|
|HOPE|30/30|100.0%|0.191|30.066|3,006.647|45.140|0|0|0|9.338|3.482|3,064.607|132.89|

[Case data](cases/Case08.mat) · [Plot data](figures/data/HA_CG_08_01.npz) · [Cost key](#cost-of-an-accepted-plan) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-09)

### Case 09

**Pillar choice · two-sided parking approach.** A pillar interrupts the approach to a curbside slot. The open apron allows approaches on either side of the pillar.

![Case 09. HA_CG vehicle footprints and signed reference and tracked speeds.](figures/case-09.png)

**Best contact-free cost 2,315.783** · BiRRT_HCR, trial 20.

|Planner|Solved|Success|Plan s|Execution s|100T|Smooth|Open rejects|Closed|Start|Goal|Track|Cost|Loss %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BiRRT_HC|30/30|100.0%|0.035|39.657|3,965.678|65.175|0|0|0|5.42e-23|12.138|4,042.992|74.58|
|BiRRT_HCR|30/30|100.0%|0.120|55.863|5,586.277|71.908|0|0|0|4.84e-23|7.902|5,666.088|144.67|
|CC_PRM|30/30|100.0%|0.224|47.761|4,776.120|57.105|0|0|0|5.39e-23|4.094|4,837.319|108.88|
|LamirauxSmooth|30/30|100.0%|51.874|566.239|56,623.867|3,397.183|0|0|0|2.86e-24|182.870|60,203.920|2,499.72|
|LaumondRS|30/30|100.0%|23.111|72.704|7,270.350|70.956|0|0|0|5.49e-24|1.160|7,342.466|217.06|
|RTR_TTS|20/30|66.7%|6.867|213.575|21,357.493|222.306|0|0.100|0|3.58e-17|3,037.470|24,617.368|963.03|
|Sinusoid_RTR|9/30|30.0%|4.119|137.470|13,747.010|265.379|0|0|2.28e-26|1.40e-25|89.946|14,102.334|508.97|
|BIAGT|1/1|100.0%|12.522|65.640|6,563.985|79.710|0|0|0|1.23e-24|1.002|6,644.696|186.93|
|BicchiTangents|1/1|100.0%|0.228|30.424|3,042.434|30.557|0|0|0|5.63e-24|0.662|3,073.653|32.73|
|BL_Dijkstra|1/1|100.0%|21.489|43.638|4,363.760|40.311|0|0|0|1,673.541|1.577|6,079.190|162.51|
|CPRM|30/30|100.0%|20.499|60.846|6,084.602|63.957|0|0|0|1.67e-24|197.967|6,346.526|174.06|
|DPGrid|1/1|100.0%|88.662|22.797|2,279.685|25.481|0|0|4.63e-25|1.97e-26|70.415|2,375.581|2.58|
|GraphBellman|0/1|0.0%|24.367|—|—|—|0|—|—|—|—|—|—|
|HA_CG|1/1|100.0%|25.622|39.986|3,998.637|52.024|0|0|0|4.38e-13|114.498|4,165.159|79.86|
|HJBA|30/30|100.0%|3.502|52.113|5,211.299|49.481|0|0|0|5.33e-24|1.462|5,262.242|127.23|
|OSEHS|1/1|100.0%|4.682|34.401|3,440.128|39.056|0|0|0|5.68e-24|2.320|3,481.504|50.34|
|RRTStarConnect|30/30|100.0%|0.077|54.025|5,402.474|65.521|0|0|0|1.58e-20|5.691|5,473.686|136.36|
|SmoothBiRRT|23/30|76.7%|40.837|54.970|5,496.978|70.804|0|0|0|1.63e-23|9.655|5,577.437|140.84|
|TEB|30/30|100.0%|34.161|41.158|4,115.762|50.267|0|0|0|2.47e-24|115.521|4,281.550|84.89|
|WGRRT|30/30|100.0%|0.826|66.574|6,657.390|91.228|0|0|0|4.17e-22|2.933|6,751.551|191.55|
|AnytimePSRO|1/1|100.0%|26.390|25.700|2,570.012|26.244|0|1.704|0|0|184.197|2,782.157|20.14|
|BOMP|1/1|100.0%|29.862|24.518|2,451.797|26.189|0|2.355|0|0|696.041|3,176.382|37.16|
|DFTPAV_Path|0/1|0.0%|26.095|—|—|—|0|—|—|—|—|—|—|
|DL_IAPS_PJSO|1/1|100.0%|39.291|62.754|6,275.354|39.693|0|0|1.14e-23|7.01e-24|6.261|6,321.308|172.97|
|Eta3|0/1|0.0%|117.850|—|—|—|0|—|—|—|—|—|—|
|H_OBCA|1/1|100.0%|29.129|19.744|1,974.446|26.947|0|1.967|0|1.01e-27|16.220|2,019.580|0.08|
|HyperplaneOCP|0/1|0.0%|113.505|—|—|—|0|—|—|—|—|—|—|
|IndirectOCP|0/1|0.0%|43.449|—|—|—|0|—|—|—|—|—|—|
|KinoDeform|29/30|96.7%|5.681|37.407|3,740.655|55.234|0|0|0|6.79e-28|2.478|3,798.367|64.02|
|LIOM|1/1|100.0%|68.133|56.400|5,639.995|126.959|0|0|0|4.32e-13|1,324.401|7,091.355|206.22|
|PointPotentialOCP|0/1|0.0%|120.744|—|—|—|0|—|—|—|—|—|—|
|RITP|1/1|100.0%|23.580|61.116|6,111.595|40.745|0|0.260|9.35e-25|3.81e-24|0.808|6,153.408|165.72|
|SE2_NMPC|0/1|0.0%|113.891|—|—|—|0|—|—|—|—|—|—|
|SLiFS|1/1|100.0%|30.017|46.074|4,607.375|56.162|0|0|0|2.47e-24|324.716|4,988.253|115.40|
|STC|0/1|0.0%|36.793|—|—|—|0|—|—|—|—|—|—|
|TDR_OBCA|0/1|0.0%|103.119|—|—|—|0|—|—|—|—|—|—|
|TPCKC|0/1|0.0%|116.521|—|—|—|0|—|—|—|—|—|—|
|TriangleArea|1/1|100.0%|25.185|24.205|2,420.515|33.092|0|1.357|0|0|466.235|2,921.200|26.14|
|VPF|1/1|100.0%|29.284|23.284|2,328.422|31.628|0|0|0|0|42.140|2,402.190|3.73|
|GuidanceRules|0/1|0.0%|0.018|—|—|—|1|—|—|—|—|—|—|
|FeedbackParking|0/1|0.0%|0.168|—|—|—|0|—|—|—|—|—|—|
|NeuralFieldParking|1/1|100.0%|8.127|63.772|6,377.177|95.243|0|0|0|1.48e-19|2.270|6,474.690|179.59|
|HOPE|30/30|100.0%|3.945|717.494|71,749.441|1,848.217|0|0.015|0|4.998|379.102|73,981.773|3,094.68|

[Case data](cases/Case09.mat) · [Plot data](figures/data/HA_CG_09_01.npz) · [Cost key](#cost-of-an-accepted-plan) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-10)

### Case 10

**Wall-side bay · parking at aisle end.** A side wall bounds the bay at the end of the aisle. The goal leaves about 0.51 m behind the vehicle at the back wall.

![Case 10. HA_CG vehicle footprints and signed reference and tracked speeds.](figures/case-10.png)

**Best contact-free cost 1,167.234** · HyperplaneOCP, trial 1.

|Planner|Solved|Success|Plan s|Execution s|100T|Smooth|Open rejects|Closed|Start|Goal|Track|Cost|Loss %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BiRRT_HC|30/30|100.0%|0.039|55.815|5,581.461|93.069|0|0|0|1.01e-22|17.504|5,692.034|387.65|
|BiRRT_HCR|30/30|100.0%|0.158|71.390|7,139.035|91.310|0|0|0|1.06e-22|7.997|7,238.342|520.13|
|CC_PRM|30/30|100.0%|0.461|53.250|5,324.975|62.688|0|0|0|2.83e-22|4.758|5,392.422|361.98|
|LamirauxSmooth|30/30|100.0%|16.027|55.858|5,585.783|102.085|0|0|2.53e-28|6.77e-24|9.070|5,696.937|388.07|
|LaumondRS|30/30|100.0%|15.811|32.397|3,239.656|30.182|0|0|0|2.16e-23|1.632|3,271.470|180.28|
|RTR_TTS|30/30|100.0%|0.032|60.451|6,045.148|28.131|0|0|0|5.50e-22|138.097|6,211.376|432.14|
|Sinusoid_RTR|8/30|26.7%|6.141|125.440|12,543.971|203.353|0|0|3.70e-25|9.18e-24|52.577|12,799.901|996.60|
|BIAGT|1/1|100.0%|3.717|69.591|6,959.079|55.019|0|0|0|8.77e-24|1.168|7,015.266|501.02|
|BicchiTangents|1/1|100.0%|0.205|42.102|4,210.199|54.082|0|0|0|2.25e-22|2.038|4,266.319|265.51|
|BL_Dijkstra|1/1|100.0%|7.598|45.140|4,514.017|35.500|0|0|0|989.790|17.902|5,557.209|376.10|
|CPRM|30/30|100.0%|10.080|79.289|7,928.859|81.643|0|0|2.53e-28|1.46e-24|178.533|8,189.035|601.58|
|DPGrid|1/1|100.0%|5.951|24.520|2,452.013|22.708|0|0|8.11e-24|1.97e-26|126.680|2,601.401|122.87|
|GraphBellman|0/1|0.0%|23.417|—|—|—|0|—|—|—|—|—|—|
|HA_CG|1/1|100.0%|17.161|33.832|3,383.179|36.314|0|0|0|8.85e-13|78.315|3,497.808|199.67|
|HJBA|30/30|100.0%|0.984|48.947|4,894.739|44.900|0|0|0|3.68e-24|1.629|4,941.268|323.33|
|OSEHS|0/1|0.0%|97.039|—|—|—|0|—|—|—|—|—|—|
|RRTStarConnect|30/30|100.0%|0.112|68.269|6,826.911|82.290|0|0|0|8.44e-23|7.579|6,916.780|492.58|
|SmoothBiRRT|12/30|40.0%|75.445|55.435|5,543.516|67.261|0|0|0|3.27e-23|10.683|5,621.460|381.61|
|TEB|30/30|100.0%|26.335|34.463|3,446.285|35.208|0|0|0|7.54e-24|82.352|3,563.844|205.32|
|WGRRT|29/30|96.7%|3.754|62.498|6,249.823|73.879|0|0|0|3.28e-22|4.933|6,328.635|442.19|
|AnytimePSRO|1/1|100.0%|17.869|19.986|1,998.561|17.135|0|0|0|0|141.987|2,157.683|84.85|
|BOMP|1/1|100.0%|19.470|22.783|2,278.343|14.949|0|6.162|0|0|288.056|2,587.510|121.68|
|DFTPAV_Path|1/1|100.0%|22.394|35.876|3,587.595|36.572|0|0|2.53e-28|6.36e-24|7.499|3,631.667|211.13|
|DL_IAPS_PJSO|1/1|100.0%|16.304|47.032|4,703.155|24.469|0|0|5.92e-24|7.47e-24|2.939|4,730.562|305.28|
|Eta3|1/1|100.0%|56.482|17.267|1,726.716|32.520|0|0.750|2.53e-28|2.44e-20|1.898|1,761.884|50.95|
|H_OBCA|1/1|100.0%|18.253|17.006|1,700.570|20.675|0|1.289|0|6.47e-26|4.923|1,727.456|48.00|
|HyperplaneOCP|1/1|100.0%|76.391|11.420|1,141.974|19.346|0|0|0|6.47e-26|5.914|1,167.234|0|
|IndirectOCP|1/1|100.0%|22.247|11.773|1,177.329|21.345|0|0|0|0|2.984|1,201.658|2.95|
|KinoDeform|29/30|96.7%|7.311|40.307|4,030.726|54.985|0|0|0|7.47e-27|2.748|4,088.459|250.27|
|LIOM|1/1|100.0%|63.413|91.125|9,112.470|155.427|0|0|0|3.36e-15|906.378|10,174.275|771.66|
|PointPotentialOCP|0/1|0.0%|109.280|—|—|—|0|—|—|—|—|—|—|
|RITP|1/1|100.0%|15.833|42.021|4,202.082|23.329|0|0|8.32e-25|2.66e-24|0.865|4,226.276|262.08|
|SE2_NMPC|0/1|0.0%|106.836|—|—|—|0|—|—|—|—|—|—|
|SLiFS|1/1|100.0%|36.116|41.665|4,166.500|40.203|0|0|0|7.54e-24|310.211|4,516.915|286.98|
|STC|0/1|0.0%|20.174|—|—|—|0|—|—|—|—|—|—|
|TDR_OBCA|1/1|100.0%|20.041|26.232|2,623.173|31.878|0|3.909|0|6.47e-26|411.379|3,070.338|163.04|
|TPCKC|0/1|0.0%|113.719|—|—|—|0|—|—|—|—|—|—|
|TriangleArea|1/1|100.0%|18.013|19.161|1,916.062|47.365|0|0.572|0|0|279.006|2,243.004|92.16|
|VPF|1/1|100.0%|17.762|18.143|1,814.292|26.745|0|0|0|0|35.756|1,876.793|60.79|
|GuidanceRules|0/1|0.0%|0.017|—|—|—|1|—|—|—|—|—|—|
|FeedbackParking|0/1|0.0%|14.176|—|—|—|0|—|—|—|—|—|—|
|NeuralFieldParking|1/1|100.0%|6.301|53.514|5,351.433|54.699|0|0|0|2.10e-15|0.991|5,407.123|363.24|
|HOPE|24/30|80.0%|6.147|84.588|8,458.834|126.050|0|0|0|15.546|5.678|8,606.108|637.31|

[Case data](cases/Case10.mat) · [Plot data](figures/data/HA_CG_10_01.npz) · [Cost key](#cost-of-an-accepted-plan) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-11)

### Case 11

**Tandem carport · rear position parking.** The target lies behind an occupied tandem space. Four roof-support columns constrain the approach along the sides of the carport.

![Case 11. HA_CG vehicle footprints and signed reference and tracked speeds.](figures/case-11.png)

**Best contact-free cost 914.132** · SE2_NMPC, trial 1.

|Planner|Solved|Success|Plan s|Execution s|100T|Smooth|Open rejects|Closed|Start|Goal|Track|Cost|Loss %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BiRRT_HC|30/30|100.0%|0.033|44.303|4,430.343|76.381|0|0|0|4.94e-23|14.719|4,521.443|394.62|
|BiRRT_HCR|30/30|100.0%|0.095|59.412|5,941.151|76.750|0|0|0|8.80e-23|7.239|6,025.139|559.11|
|CC_PRM|30/30|100.0%|0.143|45.487|4,548.654|58.261|0|0|0|4.73e-04|4.063|4,610.978|404.41|
|LamirauxSmooth|30/30|100.0%|1.337|123.084|12,308.418|236.426|0|0|1.97e-26|1.86e-24|17.459|12,562.303|1,274.23|
|LaumondRS|30/30|100.0%|0.785|38.737|3,873.702|34.221|0|0|0|8.66e-25|0.630|3,908.553|327.57|
|RTR_TTS|30/30|100.0%|0.059|22.201|2,220.133|28.893|0|0|0|2.39e-22|92.368|2,341.394|156.13|
|Sinusoid_RTR|30/30|100.0%|0.331|24.983|2,498.339|35.328|0|0|1.97e-25|3.16e-23|19.659|2,553.327|179.32|
|BIAGT|1/1|100.0%|0.161|39.689|3,968.926|51.333|0|0|0|1.28e-23|0.467|4,020.726|339.84|
|BicchiTangents|1/1|100.0%|0.220|24.695|2,469.525|29.664|0|0|0|7.28e-24|0.530|2,499.719|173.45|
|BL_Dijkstra|1/1|100.0%|19.079|42.360|4,235.988|33.744|0|0|0|728.889|0.379|4,999.000|446.86|
|CPRM|30/30|100.0%|9.525|44.583|4,458.294|46.468|0|1.380|1.97e-26|2.34e-24|262.067|4,768.209|421.61|
|DPGrid|1/1|100.0%|22.634|25.332|2,533.227|25.223|0|0|1.97e-23|0|157.234|2,715.683|197.08|
|GraphBellman|0/1|0.0%|16.593|—|—|—|0|—|—|—|—|—|—|
|HA_CG|1/1|100.0%|1.317|22.240|2,223.955|24.102|0|0|0|1.19e-12|22.859|2,270.916|148.42|
|HJBA|30/30|100.0%|1.025|51.519|5,151.869|60.625|0|0|0|3.23e-23|4.503|5,216.998|470.70|
|OSEHS|1/1|100.0%|0.719|24.488|2,448.836|32.867|0|0|0|1.85e-24|0.554|2,482.257|171.54|
|RRTStarConnect|30/30|100.0%|0.085|47.921|4,792.129|61.406|0|0|0|9.65e-23|4.836|4,858.371|431.47|
|SmoothBiRRT|30/30|100.0%|7.753|46.687|4,668.665|56.327|0|0|0|3.37e-23|5.990|4,730.983|417.54|
|TEB|30/30|100.0%|14.060|23.621|2,362.145|23.790|0|0|0|3.20e-24|23.132|2,409.067|163.54|
|WGRRT|28/30|93.3%|6.081|55.057|5,505.687|69.458|0|0|0|3.91e-22|3.687|5,578.832|510.29|
|AnytimePSRO|1/1|100.0%|4.929|11.370|1,137.017|20.492|0|0|0|0|57.294|1,214.803|32.89|
|BOMP|1/1|100.0%|11.628|12.434|1,243.393|16.862|0|0|0|0|14.377|1,274.633|39.44|
|DFTPAV_Path|1/1|100.0%|8.618|19.452|1,945.200|22.020|0|0|1.97e-26|3.96e-24|1.072|1,968.291|115.32|
|DL_IAPS_PJSO|1/1|100.0%|1.135|52.086|5,208.597|21.727|0|0|5.83e-25|4.37e-23|0.628|5,230.952|472.23|
|Eta3|1/1|100.0%|12.530|12.078|1,207.801|21.004|0|0|1.36e-25|2.46e-22|1.774|1,230.579|34.62|
|H_OBCA|1/1|100.0%|5.837|11.246|1,124.611|16.194|0|0|0|0|1.979|1,142.784|25.01|
|HyperplaneOCP|1/1|100.0%|47.295|8.842|884.219|21.197|0|0|0|0|11.004|916.420|0.25|
|IndirectOCP|1/1|100.0%|5.965|8.978|897.815|22.260|0|0|0|0|1.817|921.892|0.85|
|KinoDeform|25/30|83.3%|10.762|33.685|3,368.529|51.202|0|0|0|7.88e-28|1.821|3,421.551|274.29|
|LIOM|1/1|100.0%|93.198|60.676|6,067.616|118.105|0|0|0|2.79e-17|743.168|6,928.889|657.97|
|PointPotentialOCP|1/1|100.0%|30.806|9.451|945.088|22.804|0|0|0|6.16e-26|50.469|1,018.360|11.40|
|RITP|1/1|100.0%|0.897|37.224|3,722.353|19.511|0|0|1.23e-24|4.01e-24|0.380|3,742.244|309.38|
|SE2_NMPC|1/1|100.0%|62.928|8.770|877.011|22.342|0|0|0|0|14.780|914.132|0|
|SLiFS|1/1|100.0%|13.590|28.639|2,863.884|62.115|0|0|0|3.20e-24|124.845|3,050.844|233.74|
|STC|0/1|0.0%|7.748|—|—|—|0|—|—|—|—|—|—|
|TDR_OBCA|1/1|100.0%|9.258|23.331|2,333.109|28.604|0|0|0|0|648.567|3,010.280|229.30|
|TPCKC|0/1|0.0%|21.531|—|—|—|0|—|—|—|—|—|—|
|TriangleArea|1/1|100.0%|4.051|11.618|1,161.759|23.817|0|0|0|0|58.654|1,244.230|36.11|
|VPF|1/1|100.0%|9.986|22.562|2,256.153|41.606|0|0|0|0|209.858|2,507.617|174.32|
|GuidanceRules|0/1|0.0%|0.002|—|—|—|0|—|—|—|—|—|—|
|FeedbackParking|0/1|0.0%|4.493|—|—|—|0|—|—|—|—|—|—|
|NeuralFieldParking|1/1|100.0%|1.592|26.480|2,647.974|34.905|0|0|0|2.03e-09|0.618|2,683.497|193.56|
|HOPE|28/30|93.3%|2.404|260.426|26,042.602|524.437|1|0|0|17.984|17.163|26,602.186|2,810.10|

[Case data](cases/Case11.mat) · [Plot data](figures/data/HA_CG_11_01.npz) · [Cost key](#cost-of-an-accepted-plan) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-12)

### Case 12

**Offset doorway · wall-side garage parking.** A 3.6 m opening leads into a garage. Its centerline lies 3.0 m from the wall-side target centerline, requiring lateral repositioning inside.

![Case 12. HA_CG vehicle footprints and signed reference and tracked speeds.](figures/case-12.png)

**Best contact-free cost 1,188.973** · IndirectOCP, trial 1.

|Planner|Solved|Success|Plan s|Execution s|100T|Smooth|Open rejects|Closed|Start|Goal|Track|Cost|Loss %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BiRRT_HC|30/30|100.0%|0.035|32.181|3,218.098|52.515|0|0|0|1.93e-23|9.982|3,280.595|175.92|
|BiRRT_HCR|30/30|100.0%|0.120|43.635|4,363.483|56.282|0|0|0|2.36e-23|4.670|4,424.435|272.12|
|CC_PRM|30/30|100.0%|1.079|49.059|4,905.857|60.847|0|0|0|7.16e-23|4.007|4,970.711|318.07|
|LamirauxSmooth|30/30|100.0%|12.957|182.464|18,246.439|357.256|0|0|0|2.88e-24|19.920|18,623.615|1,466.36|
|LaumondRS|30/30|100.0%|12.181|36.734|3,673.427|35.620|0|0|0|1.78e-23|1.166|3,710.213|212.05|
|RTR_TTS|19/30|63.3%|8.927|795.977|79,597.748|700.741|0|0|0|7.65e-21|961.979|81,260.468|6,734.51|
|Sinusoid_RTR|3/30|10.0%|5.566|206.750|20,675.010|472.245|0|0|1.32e-25|4.11e-26|158.553|21,305.808|1,691.95|
|BIAGT|1/1|100.0%|3.208|51.616|5,161.649|54.092|0|0|0|4.99e-24|1.175|5,216.916|338.78|
|BicchiTangents|1/1|100.0%|0.212|30.223|3,022.304|31.774|0|0|0|4.27e-23|0.489|3,054.568|156.91|
|BL_Dijkstra|1/1|100.0%|29.621|45.177|4,517.706|44.113|0|0|0|3,061.527|1.215|7,624.561|541.27|
|CPRM|28/30|93.3%|7.117|70.756|7,075.567|76.433|0|0|0|2.52e-24|112.659|7,264.659|511.00|
|DPGrid|1/1|100.0%|27.640|24.982|2,498.239|26.337|0|0|7.89e-25|0|59.856|2,584.433|117.37|
|GraphBellman|0/1|0.0%|19.430|—|—|—|0|—|—|—|—|—|—|
|HA_CG|1/1|100.0%|12.764|32.128|3,212.770|32.256|0|0|0|1.12e-11|95.400|3,340.425|180.95|
|HJBA|30/30|100.0%|0.321|41.479|4,147.893|41.749|0|0|0|4.86e-24|1.826|4,191.467|252.53|
|OSEHS|1/1|100.0%|15.006|32.137|3,213.667|33.448|0|0|0|1.11e-23|1.295|3,248.410|173.21|
|RRTStarConnect|30/30|100.0%|0.221|41.810|4,181.012|49.781|0|0|0|1.48e-19|3.681|4,234.474|256.15|
|SmoothBiRRT|15/30|50.0%|71.390|44.500|4,449.975|51.814|0|0|0|6.12e-22|4.751|4,506.541|279.03|
|TEB|30/30|100.0%|25.038|33.287|3,328.669|31.157|0|0|0|2.12e-23|103.960|3,463.785|191.33|
|WGRRT|30/30|100.0%|4.167|51.916|5,191.616|63.164|0|0|0|1.05e-21|2.090|5,256.871|342.14|
|AnytimePSRO|1/1|100.0%|15.912|14.056|1,405.561|24.339|0|0|0|0|309.976|1,739.875|46.33|
|BOMP|1/1|100.0%|19.813|17.998|1,799.785|13.137|0|0|0|0|57.497|1,870.419|57.31|
|DFTPAV_Path|1/1|100.0%|34.599|35.328|3,532.774|30.115|0|0|0|2.20e-23|3.225|3,566.114|199.93|
|DL_IAPS_PJSO|1/1|100.0%|27.767|45.446|4,544.641|20.834|0|0|5.17e-24|4.58e-23|2.900|4,568.375|284.23|
|Eta3|1/1|100.0%|23.052|18.344|1,834.446|26.034|0|0.815|2.53e-28|1.96e-24|4.967|1,866.261|56.96|
|H_OBCA|1/1|100.0%|15.152|13.579|1,357.924|16.297|0|0.807|0|1.62e-26|4.092|1,379.120|15.99|
|HyperplaneOCP|1/1|100.0%|19.998|11.792|1,179.246|27.223|0|0|0|1.62e-26|6.171|1,212.640|1.99|
|IndirectOCP|1/1|100.0%|18.711|11.642|1,164.234|22.122|0|0|0|0|2.616|1,188.973|0|
|KinoDeform|27/30|90.0%|10.101|39.798|3,979.810|61.674|0|0|0|0|2.179|4,043.663|240.10|
|LIOM|1/1|100.0%|47.891|25.631|2,563.080|56.480|0|0|0|2.92e-11|224.023|2,843.583|139.16|
|PointPotentialOCP|1/1|100.0%|17.491|11.779|1,177.941|28.523|0|1.268|0|4.98e-24|100.034|1,307.766|9.99|
|RITP|1/1|100.0%|12.334|54.857|5,485.706|25.188|0|0|2.28e-25|2.02e-23|0.375|5,511.270|363.53|
|SE2_NMPC|1/1|100.0%|40.086|11.827|1,182.697|28.725|0|0|0|0|99.523|1,310.946|10.26|
|SLiFS|1/1|100.0%|20.303|38.464|3,846.394|38.644|0|0|0|2.12e-23|237.919|4,122.957|246.77|
|STC|0/1|0.0%|17.876|—|—|—|0|—|—|—|—|—|—|
|TDR_OBCA|1/1|100.0%|46.132|20.444|2,044.385|29.649|0|0|0|1.62e-26|274.129|2,348.163|97.50|
|TPCKC|1/1|100.0%|59.487|11.833|1,183.344|27.712|0|2.272|0|0|172.341|1,385.668|16.54|
|TriangleArea|1/1|100.0%|15.200|14.501|1,450.143|30.580|0|0|0|0|457.559|1,938.282|63.02|
|VPF|1/1|100.0%|21.463|17.813|1,781.323|32.595|0|0|0|0|52.374|1,866.292|56.97|
|GuidanceRules|0/1|0.0%|0.002|—|—|—|0|—|—|—|—|—|—|
|FeedbackParking|0/1|0.0%|9.177|—|—|—|0|—|—|—|—|—|—|
|NeuralFieldParking|1/1|100.0%|4.558|42.793|4,279.310|49.112|0|0|0|6.77e-16|1.907|4,330.329|264.21|
|HOPE|30/30|100.0%|2.188|403.449|40,344.942|721.418|0|0|0|1.97e-08|26.033|41,092.393|3,356.13|

[Case data](cases/Case12.mat) · [Plot data](figures/data/HA_CG_12_01.npz) · [Cost key](#cost-of-an-accepted-plan) · [Overall results](#overall-results) · [All scenes](#parking-scenes)

## Run and verify

Use Python 3.12 from the repository root. Verification of saved commands needs NumPy and SciPy. Fresh NMPC runs also need CasADi with IPOPT.

~~~sh
python -m pip install -r scoring/requirements.txt
python verify_release.py
python verify_release.py --replay
python scoring/aggregate.py
python results/build_readme.py --check
~~~

The first check verifies file hashes, the planner registry, trial identifiers, cost components, case minima, losses and the tables on this page. The replay check integrates stored control signals for [43 individual examples](results/examples) at steps of at most 1 ms and checks both scores and goal visits. To inspect one example, run the following command. Append `--retrack` to solve the tracking problem again.

~~~sh
python scoring/evaluate.py results/examples/LIOM_01_01.mat
~~~

### Run a planner

Follow [SETUP.md](SETUP.md) for MATLAB, external solvers, compiled modules, policy weights and preprocessing. In a fresh MATLAB session at the repository root, run one trial and prepare its scoring input.

~~~matlab
[result, receipt] = RunAndExport('GuidanceRules',4,1,'runs');
~~~

From the same directory, use Python to score the returned plan and save a replay file.

~~~sh
python scoring/evaluate.py runs/receipts/GuidanceRules_04_01.json --archive runs/example.mat --out runs/score.json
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

[Trial records](results/trials400.json) retain the original planner timings, inputs to the cost function and counts for both contact checks. [Method records](results/methods.json) supply the categories, citations and review membership. [Goal visits](results/goal_visits.json) contain the full-trace goal checks for valid runs. The tables rescore archived plans using the recorded NMPC commands and a terminal hold wherever required. The workbook and the README share the same results.

Run `python results/build_readme.py` to regenerate this page. With Matplotlib installed, `python figures/draw_cases.py` regenerates the twelve current case plots. The [plot files](figures/data) contain the original path (x, y, heading), the 400 optimization poses and timestamps, and 1,501 display samples (time, reference speed, tracked speed, tracked x and y). Collision counts use the original scoring grids. Run python figures/draw_overview.py to draw the survey overview from those same paths.
