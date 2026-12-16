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
| Loss % | For each valid attempt, compute **100 × (J / J<sub>best</sub> − 1)**. J<sub>best</sub> is the lowest valid cost observed in the same case across all planners and trials. Average within each case, then give equal weight to each case with a valid result. Lower is better. |
| Cases | Number of cases that contribute to mean loss. A zero loss counts. A case with no valid output contributes to the failure rate and stays out of the loss mean. |

**5,304 of 5,736 attempts returned valid plans.** These counts describe planning success. Contact is penalized separately. In [case 02](#case-02) and [case 09](#case-09) the lowest penalized cost includes contact. Both tables also identify the lowest cost with zero detected contact in both checks.

|Planner|Family|Survey|Solved|Success|Plan s|Execution s|Loss %|Cases|
|---|---|:---:|---:|---:|---:|---:|---:|---:|
|[BiRRT_HC](planners/BiRRT_HC)|Geometric|○|360/360|100.0%|0.496|35.031|195.83|12/12|
|[BiRRT_HCR](planners/BiRRT_HCR)|Geometric|×|340/360|94.4%|6.910|47.824|304.98|12/12|
|[CC_PRM](planners/CC_PRM)|Geometric|○|360/360|100.0%|1.522|44.239|266.79|12/12|
|[LamirauxSmooth](planners/LamirauxSmooth)|Geometric|○|360/360|100.0%|7.700|133.082|1,045.43|12/12|
|[LaumondRS](planners/LaumondRS)|Geometric|○|360/360|100.0%|6.292|36.326|201.67|12/12|
|[RTR_TTS](planners/RTR_TTS)|Geometric|×|326/360|90.6%|1.978|158.253|1,241.81|12/12|
|[Sinusoid_RTR](planners/Sinusoid_RTR)|Geometric|○|199/360|55.3%|3.098|102.954|758.12|12/12|
|[BIAGT](planners/BIAGT)|Sampling and search|×|11/12|91.7%|10.089|48.804|312.31|11/12|
|[BicchiTangents](planners/BicchiTangents)|Sampling and search|×|10/12|83.3%|0.191|25.856|122.76|10/12|
|[BL_Dijkstra](planners/BL_Dijkstra)|Sampling and search|○|11/12|91.7%|19.822|82.081|127,145.19|11/12|
|[CPRM](planners/CPRM)|Sampling and search|○|347/360|96.4%|12.575|50.896|351.28|12/12|
|[DPGrid](planners/DPGrid)|Sampling and search|×|11/12|91.7%|12.016|23.639|3,721.62|11/12|
|[GraphBellman](planners/GraphBellman)|Sampling and search|×|1/12|8.3%|24.121|41.922|202,465.05|1/12|
|[HA_CG](planners/HA_CG)|Sampling and search|○|12/12|100.0%|6.952|56.357|368.12|12/12|
|[HJBA](planners/HJBA)|Sampling and search|○|360/360|100.0%|0.655|37.123|212.67|12/12|
|[OSEHS](planners/OSEHS)|Sampling and search|○|9/12|75.0%|30.419|27.931|131.91|9/12|
|[RRTStarConnect](planners/RRTStarConnect)|Sampling and search|○|360/360|100.0%|0.359|39.741|235.12|12/12|
|[SmoothBiRRT](planners/SmoothBiRRT)|Sampling and search|×|265/360|73.6%|40.286|46.633|313.11|11/12|
|[TEB](planners/TEB)|Sampling and search|○|360/360|100.0%|25.506|39.366|229.93|12/12|
|[WGRRT](planners/WGRRT)|Sampling and search|○|354/360|98.3%|2.447|53.319|357.54|12/12|
|[AnytimePSRO](planners/AnytimePSRO)|Numerical optimization|×|12/12|100.0%|14.623|17.415|59.49|12/12|
|[BOMP](planners/BOMP)|Numerical optimization|○|12/12|100.0%|14.322|17.665|56.56|12/12|
|[DFTPAV_Path](planners/DFTPAV_Path)|Numerical optimization|○|12/12|100.0%|19.216|26.224|117.86|12/12|
|[DL_IAPS_PJSO](planners/DL_IAPS_PJSO)|Numerical optimization|○|12/12|100.0%|26.847|44.617|272.90|12/12|
|[Eta3](planners/Eta3)|Numerical optimization|×|9/12|75.0%|64.188|14.296|33.86|9/12|
|[H_OBCA](planners/H_OBCA)|Numerical optimization|○|12/12|100.0%|19.703|14.632|21.16|12/12|
|[HyperplaneOCP](planners/HyperplaneOCP)|Numerical optimization|×|8/12|66.7%|60.515|11.104|0.85|8/12|
|[IndirectOCP](planners/IndirectOCP)|Numerical optimization|○|7/12|58.3%|31.019|10.590|2,534.36|7/12|
|[KinoDeform](planners/KinoDeform)|Numerical optimization|×|332/360|92.2%|7.546|34.380|193.67|12/12|
|[LIOM](planners/LIOM)|Numerical optimization|○|12/12|100.0%|46.453|47.692|340.81|12/12|
|[PointPotentialOCP](planners/PointPotentialOCP)|Numerical optimization|○|6/12|50.0%|64.989|17.636|61.21|6/12|
|[RITP](planners/RITP)|Numerical optimization|○|12/12|100.0%|7.581|41.260|241.65|12/12|
|[SE2_NMPC](planners/SE2_NMPC)|Numerical optimization|○|5/12|41.7%|73.663|9.680|4.98|5/12|
|[SLiFS](planners/SLiFS)|Numerical optimization|×|12/12|100.0%|19.602|44.099|292.38|12/12|
|[STC](planners/STC)|Numerical optimization|×|8/12|66.7%|15.952|26.207|144.48|8/12|
|[TDR_OBCA](planners/TDR_OBCA)|Numerical optimization|○|11/12|91.7%|43.290|19.347|99.65|11/12|
|[TPCKC](planners/TPCKC)|Numerical optimization|○|8/12|66.7%|58.753|10.312|66.42|8/12|
|[TriangleArea](planners/TriangleArea)|Numerical optimization|○|12/12|100.0%|9.799|17.731|63.64|12/12|
|[VPF](planners/VPF)|Numerical optimization|○|12/12|100.0%|13.265|17.959|54.54|12/12|
|[GuidanceRules](planners/GuidanceRules)|Knowledge-based|○|7/12|58.3%|0.030|16.862|36.53|7/12|
|[FeedbackParking](planners/FeedbackParking)|Simulation-based|○|4/12|33.3%|5.923|54.180|492.17|4/12|
|[NeuralFieldParking](planners/NeuralFieldParking)|Simulation-based|○|12/12|100.0%|6.718|39.624|229.10|12/12|
|[HOPE](planners/HOPE)|Learning-based|○|351/360|97.5%|1.542|145.762|1,967.77|12/12|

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
|[DPGrid](planners/DPGrid)|×|No|No|Refine to 0.1 m near the target, cap the search at 40 layers and export poses at 0.03 m spacing.|
|[GraphBellman](planners/GraphBellman)|×|No|No|Use 0.4 m spacing, 48 heading bins and a 0.4 s policy step. Limit the rollout to 2,000 steps.|
|[HA_CG](planners/HA_CG)|○|Yes|Yes|Generate the guide at 80% of the steering curvature limit. Use conjugate-gradient smoothing with the body allowance already applied and time the sampled path.|
|[HJBA](planners/HJBA)|○|No|No|Precompute case guidance for the common geometry. Run the bidirectional search with up to eight workers and allow steering stops in the path clock.|
|[OSEHS](planners/OSEHS)|○|No|No|Sample 24 circle directions. Decrease the step factor from 0.5 to 0.0625 and enforce a minimum step of 0.015 m.|
|[RRTStarConnect](planners/RRTStarConnect)|○|No|No|Use the shared vehicle turning radius and body footprint for tree connections. Allow stopped steering when assigning time to the resulting path.|
|[SmoothBiRRT](planners/SmoothBiRRT)|×|No|No|Use the 4 × 2 cover with no extra mirror allowance. Preserve the third-tree smoothing stage and time its path with steering stops.|
|[TEB](planners/TEB)|○|Yes|Yes|Initialize with stops at reversals. Use weights of 1,000,000 for limits and dynamics and 100,000 for obstacles, with ten LM iterations per configured stage.|
|[WGRRT](planners/WGRRT)|○|No|No|Add 100 nodes per stage up to 500, using an 8 m neighborhood for the waypoint graph. Time the resulting path with steering stops.|
|[AnytimePSRO](planners/AnytimePSRO)|×|Yes|Yes|Use 400 poses and a minimum interval of 0.001 s. Allow ten outer updates, retaining a completed incumbent during refinement.|
|[BOMP](planners/BOMP)|○|Yes|Yes|Warm-start both the trajectory and separation variables. Keep 31 pseudospectral nodes and interpolate to 400 uniformly timed obstacle checks.|
|[DFTPAV_Path](planners/DFTPAV_Path)|○|Yes|Yes|Reserve curvature with a factor of 0.85 and use feasibility and obstacle weights of 5,000,000 and 1,000,000. Export the path for common timing.|
|[DL_IAPS_PJSO](planners/DL_IAPS_PJSO)|○|Yes|Yes|Place guide samples at 0.05 m spacing, shrink colliding anchor regions by a factor of 0.9 and retain the piecewise-jerk speed solution.|
|[Eta3](planners/Eta3)|×|Yes|Yes|Fit the spline using 399 intervals and up to 600 iterations. Pass sampled curvature to the path timing stage.|
|[H_OBCA](planners/H_OBCA)|○|Yes|Yes|Use the buffered vehicle polygon with zero additional optimizer gap. Initialize the dual collision constraints along the guide.|
|[HyperplaneOCP](planners/HyperplaneOCP)|×|Yes|Yes|Initialize separating planes from adjacent vehicle footprints and obstacle edges. Use 399 intervals and a 90 s native solver CPU limit.|
|[IndirectOCP](planners/IndirectOCP)|○|Yes|Yes|Initialize the state and costate solve on a stopped profile. Stretch the seed clock by 1.15 and use barrier parameters 0.1 and 0.003.|
|[KinoDeform](planners/KinoDeform)|×|No|Yes|Set tree propagation to 0.04, limit deformation to 15 s per configured solve and export the deformation mesh for checking.|
|[LIOM](planners/LIOM)|○|Yes|Yes|Use a 4 × 2 disc cover with fixed corridor boxes in each subproblem. Use a stopped phase seed, 0.1 m corridor expansion steps and up to 12 outer updates.|
|[PointPotentialOCP](planners/PointPotentialOCP)|○|Yes|Yes|Initialize the full IPOPT problem with the guide and use signed maximum potentials with a target of 1,200 obstacle samples.|
|[RITP](planners/RITP)|○|Yes|Yes|Fit separate forward and reverse segments with a maximum polynomial degree of 20. Retain the time law generated after the geometry update.|
|[SE2_NMPC](planners/SE2_NMPC)|○|Yes|Yes|Express the static maneuver at the rear axle with 399 intervals and wrapped heading differences. Check the endpoint gap before refinement.|
|[SLiFS](planners/SLiFS)|×|Yes|Yes|Use the 4 × 2 vehicle cover and 400 poses. Linearize obstacle constraints in the lifted model with up to 600 iterations.|
|[STC](planners/STC)|×|Yes|Yes|Fit corridors to a 4 × 2 vehicle cover, using 0.03 m expansion steps and a 3 m extent. Keep these corridors fixed during the solve.|
|[TDR_OBCA](planners/TDR_OBCA)|○|Yes|Yes|Use a strictly positive separation parameter of 0.000001 in the dual formulation with the common body allowance.|
|[TPCKC](planners/TPCKC)|○|Yes|Yes|Start each outer solve from the initial profile with the enlarged key-constraint set. Use up to 12 outer solves and a positive dual distance of 0.000001.|
|[TriangleArea](planners/TriangleArea)|○|Yes|Yes|Eliminate explicit corner variables, retain the native area margin of 0.01 and apply no additional distance margin beyond the buffered body.|
|[VPF](planners/VPF)|○|Yes|Yes|Start from a stopped profile, impose the configured jerk limit of 20 and retain the corner connectors between consecutive protection frames.|
|[GuidanceRules](planners/GuidanceRules)|○|No|No|Fit the two reverse arcs to the requested heading with unequal arc angles. Retain the straight preparation move and the two-arc sequence.|
|[FeedbackParking](planners/FeedbackParking)|○|No|No|Express the four phases in the local aisle frame. Resample the returned gear runs at 0.001 m, retaining the native reversal points.|
|[NeuralFieldParking](planners/NeuralFieldParking)|○|No|No|Discretize heading into 36 bins, interpolate field values and cap propagation at 10,000 ticks. Prepare the neighborhood topology for each map.|
|[HOPE](planners/HOPE)|○|No|No|Use the released HOPE_SAC1.pt policy on the CPU. Convert each map to the policy frame with 10 m padding and cap the rollout at 2,000 steps.|

## How scoring works

### What counts as a solution

1. **Finish the solver stage within 100 s.** The planner must report a complete result that meets the applicable solver termination or progress criterion. A candidate left in memory after a failed solve cannot qualify on that basis alone. The [output adapter](scoring/ExportSceneReferences.m) reads the underlying solver flag when a wrapper combines convergence with a separate quality test. The trial record preserves both decisions.
2. **Connect the prescribed poses.** At both open-loop endpoints the absolute error must be at most 5 cm in each coordinate and at most 1° in wrapped heading. The initial and final speeds must be within 0.01 m/s of rest. The [validity checks](scoring/local_tracking.py) reject malformed samples, disconnected segments, impossible travel times and violations of the physical bounds.
3. **Score each valid plan.** Contact and imperfect closed-loop tracking add cost. They do not change the planning flag. A failed trial receives no cost or loss. Its measured planning time still counts.

The vehicle has a 2.8 m wheelbase, 0.96 m front overhang, 0.929 m rear overhang and 1.942 m width. Speed is bounded by 2.5 m/s in either direction, acceleration by 1 m/s², steering angle by 0.7 rad and steering rate by 0.5 rad/s. Planners receive a 1 cm allowance on each side. Both collision tests use the uninflated physical rectangle.

### Which configurations are checked

| Stage | Samples and interpretation |
|---|---|
| Open loop · p | For a numerical optimizer, test the 400 collision configurations on its equally spaced time mesh, including both endpoints. For every other output, test the original discrete path or trajectory poses. Divide the number of poses in contact by the number checked. Extra interpolation points do not enter this count. |
| Tracking reference | The controller follows a submitted trajectory on its native time grid. A path receives a bounded speed profile with stops for reversals and stationary steering when required. These timestamps guide the controller. |
| Execution time T | Measure elapsed **simulation** time through the full reference. If the car is still moving, hold the final pose at zero target speed and keep tracking until the first control update with speed magnitude at most 0.01 m/s. Include the hold in contact, effort and tracking calculations. |
| Closed loop · q | A common nonlinear model predictive controller tracks the reference at 0.1 s intervals with a 20-step horizon. A bounded bicycle model advances at steps of at most 1 ms. Divide the number of executed frames in contact by all integrated frames, including the first and last. |
| Contact | The [separating-axis test](scoring/scene_geometry.py) checks each vehicle rectangle against the obstacle polygons. Touching counts as contact. A sample touching two obstacles counts once. Both p and q lie between zero and one. |

An obstacle crossing between two clear optimization nodes adds no open-loop point penalty. If the simulated vehicle contacts an obstacle there, the closed-loop frames contribute to q. A tracker that steers clear of an open-loop contact still leaves the penalty for p in the score.

### The seven cost terms

**J = 100T + Smooth + Open + Closed + Start + Goal + Track**. The components use seconds, metres and radians, with heading errors normalized by 1°. Planning latency appears only in the timing column.

| Column | Contribution to J | Measurement |
|---|---|---|
| 100T | 100 × T | Elapsed closed-loop simulation time to rest, in seconds. |
| Smooth | 1 × ∫(a² + v²ω²) dt + 1 × ∫φ² dt + 5 × N | All terms use **closed-loop** motion. The symbols denote acceleration a, speed v, steering rate ω and steering angle φ. N counts sign changes after excluding speeds below 0.01 m/s in magnitude. |
| Open | **100 × p** | Fraction of submitted configurations in contact. |
| Closed | **10 × q** | Fraction of executed frames in contact. |
| Start | 100,000 × [(Δx / 0.01)² + (Δy / 0.01)² + (Δθ / 1°)²] | Open-loop initial pose error. |
| Goal | Same formula at the target | Open-loop final pose error. |
| Track | 10,000 × (A + G) × (1 + 10,000 r²) | Discrepancy between planned and executed motion over the full horizon. |

**Tracking.** A sums the absolute triangle areas between corresponding path segments, so deviations on opposite sides cannot cancel. G is the time mean of squared position error plus (2.8 × wrapped heading error in radians)². Project the final executed pose onto the reference using that same pose distance. The last closest sample gives r, the fraction of planned distance still remaining. An early stop can therefore increase the tracking cost even on a straight path.

**Example.** In case 02, GuidanceRules touched obstacles at 28 of 242 submitted poses and 3,353 of 16,235 executed frames. The two contributions are 11.570 and 2.065. Both grow linearly from zero. Even full contact in both checks adds at most 110 points, equivalent to 1.1 s of maneuver duration. This tradeoff makes the contact columns essential when interpreting a low cost.

### Did the tracked vehicle reach the goal region?

The [goal check](scoring/goal_visit.py) inspects every executed frame, including frames before the last one. It records entry into the ±5 cm box around the target and separately checks whether the heading was also within 1° **in that same frame**. It records the first such time and the final errors. Entering the box alone does not establish a stationary finish.

| Closed-loop diagnostic | Valid plans meeting it |
|---|---:|
| Entered the position box at least once | 5,304 / 5,304 |
| Met position and heading together at least once | 5,299 / 5,304 |
| Met position and heading together in the final frame | 5,299 / 5,304 |

The five exceptions to the combined test were CPRM (case 01, trials 15 and 21, and case 04, trial 17), IndirectOCP (case 07, trial 1) and TPCKC (case 08, trial 1). The [per-trial diagnostics](results/goal_visits.json) accompany the continuous tracking penalty. The success denominator stays tied to open-loop planning.

### Timing and repeatability

**Planning.** Each attempt records **planning_s = seed_search_s + solver_stage_s**. The 100 s limit applies to the solver stage. An anytime solver targets the earlier of 100 s or twice the first-solution time. A solver overrun counts as unsuccessful and its measured time remains in the mean. Offline preparation, worker startup, policy loading, simulation and scoring are outside this clock. HJBA uses up to eight workers. HOPE runs inference on the CPU.

For the 22 planners marked in [Implementation adaptations](#implementation-adaptations), the shared hybrid A* search ran once per map. Each dependent attempt receives the full measured time for its map, including repeated trials and unsuccessful calls. A search run inside the timed call is already included. The [case files](data/shared_seeds_1cm/f080) store these values as **generation_wall_s**.

|Case|Search (s)|Case|Search (s)|Case|Search (s)|
|:---:|---:|:---:|---:|:---:|---:|
|01|1.0609908|05|0.5206321|09|23.0444110|
|02|14.8524622|06|6.6057552|10|15.7644798|
|03|0.1517057|07|0.0553527|11|0.7193972|
|04|0.0889655|08|0.3628574|12|12.1290863|

For example, LIOM in [case 10](#case-10) used 15.764 s for search and 86.385 s for the solver. Its 102.149 s planning time includes both stages. The solver met its deadline.

**Execution.** Each valid result has an **execution_s** measured from the first to the last integrated vehicle state. **terminal_hold_s** identifies the part spent settling after the reference ends. **final_speed_mps** records the signed speed at completion. Only execution contributes to the duration term in the cost. The two time columns are reported independently.

The seed is `261210000 + 100 × case_id + trial`, with indices starting at one. Some repeats coincide when a random refinement stage is never reached. Each implementation uses the same [settings](protocol/selected_settings.json) across all cases. These settings were adapted on the twelve cases. The figures and scores describe this benchmark and the recorded implementations.

[Scoring code](scoring/local_tracking.py) · [Tracker weights](scoring/tracker_settings.json) · [Reference construction](evaluation/+cpe/MakeReference.m) · [Aggregation code](scoring/aggregate.py) · [Protocol details](scoring/README.md)

## Results by case

Each table covers all 43 planners. **Solved** counts valid runs. **Plan s** averages elapsed planning seconds across every run. **Execution s** averages simulated time to rest for valid runs. The seven cost columns, **Cost** and **Loss %** average valid runs only. A dash means no valid result. A reported zero is measured. A small nonzero number may use scientific notation.

Each reference below is an individual trial. A stochastic method can supply the lowest-cost trial while its average loss remains positive. The comparison uses full precision before rounding. The [workbook](results/CommonParking.xlsx?raw=true) includes the individual trials below each case table.

The footprints and signed speeds use **HA_CG, trial 1** throughout. The path length follows the submitted rear-axle polyline. The blue profile is the timed reference and the dashed orange profile is the simulated response.

[01](#case-01) · [02](#case-02) · [03](#case-03) · [04](#case-04) · [05](#case-05) · [06](#case-06) · [07](#case-07) · [08](#case-08) · [09](#case-09) · [10](#case-10) · [11](#case-11) · [12](#case-12)

### Case 01

**Parallel · open slot.** Two parked cars and a curb define a nominal 7.0 m parallel slot. The vehicle starts oblique to the curb.

![Case 01. HA_CG vehicle footprints and signed reference and tracked speeds.](figures/case-01.png)

**Lowest cost 1,102.001** · SE2_NMPC, trial 1. No contact was detected in either check for this run.

|Planner|Solved|Success|Plan s|Execution s|100T|Smooth|Open|Closed|Start|Goal|Track|Cost|Loss %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BiRRT_HC|30/30|100.0%|0.064|32.477|3,247.718|53.951|0|0|0|2.21e-20|11.670|3,313.339|200.67|
|BiRRT_HCR|30/30|100.0%|0.137|36.834|3,683.357|48.794|0|0|0|2.12e-20|4.586|3,736.737|239.09|
|CC_PRM|30/30|100.0%|0.229|39.963|3,996.307|49.481|0|0|0|4.60e-20|2.890|4,048.678|267.39|
|LamirauxSmooth|30/30|100.0%|1.603|198.874|19,887.360|378.004|0|0|0|1.83e-21|30.485|20,295.849|1,741.73|
|LaumondRS|30/30|100.0%|1.076|41.632|4,163.194|38.252|0|0|0|1.78e-20|0.968|4,202.414|281.34|
|RTR_TTS|26/30|86.7%|2.697|133.279|13,327.911|145.667|0|0|0|3.18e-19|2,937.328|16,410.906|1,389.19|
|Sinusoid_RTR|19/30|63.3%|2.863|99.324|9,932.386|201.379|0|0|6.54e-23|1.08e-22|56.735|10,190.500|824.73|
|BIAGT|1/1|100.0%|2.305|32.717|3,271.740|39.869|0|0|0|1.28e-21|1.382|3,312.991|200.63|
|BicchiTangents|0/1|0.0%|0.193|—|—|—|—|—|—|—|—|—|—|
|BL_Dijkstra|1/1|100.0%|33.136|87.510|8,751.043|69.953|0|0|0|1,301,474.470|6.908|1,310,302.375|118,802.05|
|CPRM|30/30|100.0%|17.764|37.422|3,742.214|42.045|0|0|0|2.04e-21|497.050|4,281.308|288.50|
|DPGrid|1/1|100.0%|12.271|19.373|1,937.260|25.776|0|0|51,930.954|2.47e-22|98.410|53,992.399|4,799.49|
|GraphBellman|0/1|0.0%|23.522|—|—|—|—|—|—|—|—|—|—|
|HA_CG|1/1|100.0%|1.950|42.663|4,266.341|38.875|0|0|0|3.03e-09|2.004|4,307.220|290.85|
|HJBA|30/30|100.0%|0.352|29.904|2,990.430|36.239|0|0|0|5.07e-21|1.718|3,028.386|174.81|
|OSEHS|1/1|100.0%|17.521|25.709|2,570.943|31.108|0|0|0|1.43e-21|1.388|2,603.439|136.25|
|RRTStarConnect|30/30|100.0%|0.048|30.925|3,092.505|40.588|0|0|0|5.38e-21|2.154|3,135.246|184.50|
|SmoothBiRRT|29/30|96.7%|14.262|42.188|4,218.819|58.543|0|0|0|1.34e-20|8.017|4,285.379|288.87|
|TEB|30/30|100.0%|14.597|30.539|3,053.893|32.533|0|0|0|1.09e-20|8.898|3,095.325|180.88|
|WGRRT|30/30|100.0%|0.247|54.532|5,453.197|72.149|0|0|0|4.18e-21|2.344|5,527.690|401.60|
|AnytimePSRO|1/1|100.0%|15.204|13.553|1,355.263|20.516|0|0|0|0|148.795|1,524.574|38.35|
|BOMP|1/1|100.0%|6.929|16.071|1,607.068|17.544|0|0.013|0|0|27.628|1,652.253|49.93|
|DFTPAV_Path|1/1|100.0%|18.831|27.963|2,796.320|27.514|0|0|0|5.69e-21|1.824|2,825.658|156.41|
|DL_IAPS_PJSO|1/1|100.0%|9.001|43.178|4,317.809|21.249|0|0|1.41e-20|1.47e-20|1.637|4,340.695|293.89|
|Eta3|1/1|100.0%|67.941|17.214|1,721.400|24.352|0|0|1.01e-24|9.99e-21|2.029|1,747.781|58.60|
|H_OBCA|1/1|100.0%|18.158|12.850|1,285.005|19.058|0|0.012|0|1.62e-23|1.494|1,305.569|18.47|
|HyperplaneOCP|1/1|100.0%|85.913|10.761|1,076.083|24.505|0|0|0|1.62e-23|7.606|1,108.193|0.56|
|IndirectOCP|1/1|100.0%|28.891|11.072|1,107.211|25.751|0|0|0|0|113.669|1,246.631|13.12|
|KinoDeform|29/30|96.7%|3.979|32.391|3,239.082|57.837|0|0|0|0|1.776|3,298.696|199.34|
|LIOM|1/1|100.0%|7.777|30.364|3,036.381|36.829|0|0|0|6.64e-09|143.178|3,216.387|191.87|
|PointPotentialOCP|1/1|100.0%|34.635|29.886|2,988.553|17.432|0|0.022|0|2.47e-22|2.036|3,008.042|172.96|
|RITP|1/1|100.0%|12.909|46.584|4,658.443|23.238|0|0|1.05e-21|5.13e-21|0.241|4,681.921|324.86|
|SE2_NMPC|1/1|100.0%|38.029|10.657|1,065.675|26.364|0|0|0|0|9.963|1,102.001|0|
|SLiFS|1/1|100.0%|8.756|36.617|3,661.687|26.056|0|0|0|1.09e-20|156.784|3,844.527|248.87|
|STC|1/1|100.0%|13.482|16.946|1,694.634|19.361|0|0|0|1.62e-23|127.448|1,841.444|67.10|
|TDR_OBCA|1/1|100.0%|47.186|17.463|1,746.292|27.595|0|0|0|1.22e-22|552.390|2,326.277|111.10|
|TPCKC|1/1|100.0%|43.248|10.597|1,059.729|26.084|0|0.007|0|0|373.456|1,459.274|32.42|
|TriangleArea|1/1|100.0%|3.094|13.570|1,357.020|27.943|0|0|0|0|115.596|1,500.559|36.17|
|VPF|1/1|100.0%|8.142|13.463|1,346.331|20.900|0|0|0|0|6.890|1,374.120|24.69|
|GuidanceRules|1/1|100.0%|0.221|16.176|1,617.638|20.845|2.479|1.467|0|9.87e-22|1.875|1,644.304|49.21|
|FeedbackParking|1/1|100.0%|4.201|42.648|4,264.792|52.943|0|0|2.06e-22|4.05e-24|375.406|4,693.141|325.87|
|NeuralFieldParking|1/1|100.0%|8.092|25.765|2,576.464|31.141|0|0|0|2.10e-07|0.996|2,608.600|136.71|
|HOPE|30/30|100.0%|0.175|35.709|3,570.925|49.544|0|0|0|9,272.160|1.223|12,893.852|1,070.04|

[Case data](cases/Case01.mat) · [Plot data](figures/data/HA_CG_01_01.npz) · [Cost key](#the-seven-cost-terms) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-02)

### Case 02

**Parallel · compact slot.** The start and goal match the first task. Shortening the nominal slot to 5.9 m reduces the space available for swinging the front end.

![Case 02. HA_CG vehicle footprints and signed reference and tracked speeds.](figures/case-02.png)

**Lowest cost 1,653.993** · GuidanceRules, trial 1. This run had contact at 28/242 submitted poses and 3,353/16,235 executed frames. **Lowest cost with no detected contact 1,723.059** · HyperplaneOCP, trial 1.

|Planner|Solved|Success|Plan s|Execution s|100T|Smooth|Open|Closed|Start|Goal|Track|Cost|Loss %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BiRRT_HC|30/30|100.0%|5.632|47.626|4,762.639|85.409|0|1.48e-05|0|3.16e-20|10.727|4,858.775|193.76|
|BiRRT_HCR|10/30|33.3%|81.756|63.665|6,366.477|96.566|0|0|0|2.65e-20|7.139|6,470.183|291.19|
|CC_PRM|30/30|100.0%|15.257|91.868|9,186.808|171.103|0|0|0|20.703|4.594|9,383.209|467.31|
|LamirauxSmooth|30/30|100.0%|15.606|306.941|30,694.064|622.406|0|0|0|1.24e-21|42.872|31,359.342|1,795.98|
|LaumondRS|30/30|100.0%|14.865|36.060|3,605.953|41.909|0|0|0|6.26e-23|1.209|3,649.070|120.62|
|RTR_TTS|24/30|80.0%|2.918|324.522|32,452.220|247.117|0|0.001|0|1.35e-18|4,308.013|37,007.351|2,137.45|
|Sinusoid_RTR|13/30|43.3%|4.442|166.732|16,673.183|503.157|0|0|1.08e-22|4.00e-22|240.894|17,417.235|953.04|
|BIAGT|1/1|100.0%|1.487|56.908|5,690.789|76.361|0|0|0|6.02e-21|1.530|5,768.680|248.77|
|BicchiTangents|0/1|0.0%|0.159|—|—|—|—|—|—|—|—|—|—|
|BL_Dijkstra|0/1|0.0%|33.815|—|—|—|—|—|—|—|—|—|—|
|CPRM|22/30|73.3%|17.321|55.311|5,531.097|59.336|0|0|0|1.84e-21|187.255|5,777.688|249.32|
|DPGrid|0/1|0.0%|0.476|—|—|—|—|—|—|—|—|—|—|
|GraphBellman|0/1|0.0%|23.111|—|—|—|—|—|—|—|—|—|—|
|HA_CG|1/1|100.0%|15.070|59.112|5,911.200|64.344|0|0|0|2.35e-08|3.752|5,979.295|261.51|
|HJBA|30/30|100.0%|0.308|37.603|3,760.252|44.543|0|0|0|3.20e-21|1.826|3,806.621|130.15|
|OSEHS|1/1|100.0%|18.644|35.646|3,564.557|36.314|0|0|0|9.96e-23|1.189|3,602.060|117.78|
|RRTStarConnect|30/30|100.0%|3.547|38.819|3,881.915|49.003|0|0|0|4.56e-21|2.084|3,933.002|137.79|
|SmoothBiRRT|0/30|0.0%|97.038|—|—|—|—|—|—|—|—|—|—|
|TEB|30/30|100.0%|27.877|36.635|3,663.542|41.234|0|0|0|3.00e-21|14.836|3,719.612|124.89|
|WGRRT|27/30|90.0%|1.906|51.393|5,139.306|69.160|0|0|0|8.45e-20|2.062|5,210.528|215.03|
|AnytimePSRO|1/1|100.0%|23.153|17.911|1,791.053|24.598|0|0|0|0|166.389|1,982.040|19.83|
|BOMP|1/1|100.0%|25.944|20.527|2,052.731|23.580|0|0.016|0|0|237.861|2,314.188|39.92|
|DFTPAV_Path|1/1|100.0%|20.278|23.441|2,344.084|32.907|0|0|0|8.02e-22|1.492|2,378.483|43.80|
|DL_IAPS_PJSO|1/1|100.0%|29.579|51.525|5,152.472|28.083|0|0|9.10e-22|2.97e-20|2.606|5,183.161|213.37|
|Eta3|0/1|0.0%|111.801|—|—|—|—|—|—|—|—|—|—|
|H_OBCA|1/1|100.0%|24.167|17.870|1,787.025|17.138|0|0.016|0|2.53e-23|2.107|1,806.287|9.21|
|HyperplaneOCP|1/1|100.0%|73.488|16.965|1,696.492|23.799|0|0|0|1.01e-24|2.767|1,723.059|4.18|
|IndirectOCP|0/1|0.0%|48.118|—|—|—|—|—|—|—|—|—|—|
|KinoDeform|15/30|50.0%|34.387|38.799|3,879.940|78.329|0|0|0|0|1.835|3,960.103|139.43|
|LIOM|1/1|100.0%|57.863|29.194|2,919.367|38.692|0|0|0|1.05e-06|222.824|3,180.883|92.32|
|PointPotentialOCP|1/1|100.0%|25.870|19.516|1,951.611|30.101|0|0.019|0|2.47e-22|1.844|1,983.575|19.93|
|RITP|1/1|100.0%|15.896|45.557|4,555.678|28.198|0|0|2.37e-21|2.19e-21|0.451|4,584.326|177.17|
|SE2_NMPC|0/1|0.0%|106.628|—|—|—|—|—|—|—|—|—|—|
|SLiFS|1/1|100.0%|32.005|42.724|4,272.389|53.353|0|0|0|3.00e-21|229.246|4,554.988|175.39|
|STC|1/1|100.0%|20.434|25.028|2,502.808|32.136|0|0|0|2.53e-23|189.381|2,724.325|64.71|
|TDR_OBCA|1/1|100.0%|56.969|22.169|2,216.906|28.067|0|0.623|0|6.26e-18|359.419|2,605.014|57.50|
|TPCKC|0/1|0.0%|114.753|—|—|—|—|—|—|—|—|—|—|
|TriangleArea|1/1|100.0%|17.406|18.169|1,816.870|30.392|0|0|0|0|202.712|2,049.974|23.94|
|VPF|1/1|100.0%|33.045|20.862|2,086.166|27.926|0|0|0|0|20.707|2,134.799|29.07|
|GuidanceRules|1/1|100.0%|0.023|16.176|1,617.638|20.845|11.570|2.065|0|9.87e-22|1.875|1,653.993|0|
|FeedbackParking|1/1|100.0%|3.774|43.075|4,307.497|52.165|0|0|2.06e-22|4.05e-24|338.179|4,697.840|184.03|
|NeuralFieldParking|1/1|100.0%|20.509|55.479|5,547.900|92.346|0|0|0|2.88e-08|1.241|5,641.486|241.08|
|HOPE|30/30|100.0%|0.384|77.147|7,714.716|152.104|0|0|0|43,564.423|1.977|51,433.220|3,009.64|

[Case data](cases/Case02.mat) · [Plot data](figures/data/HA_CG_02_01.npz) · [Cost key](#the-seven-cost-terms) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-03)

### Case 03

**Perpendicular · skewed neighbors.** The two neighboring vehicles are skewed relative to the bay. The rear wall limits how far the vehicle can back in while straightening.

![Case 03. HA_CG vehicle footprints and signed reference and tracked speeds.](figures/case-03.png)

**Lowest cost 1,012.225** · PointPotentialOCP, trial 1. No contact was detected in either check for this run.

|Planner|Solved|Success|Plan s|Execution s|100T|Smooth|Open|Closed|Start|Goal|Track|Cost|Loss %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BiRRT_HC|30/30|100.0%|0.015|28.152|2,815.229|47.764|0|0|0|1.90e-20|10.509|2,873.502|183.88|
|BiRRT_HCR|30/30|100.0%|0.051|33.998|3,399.761|44.348|0|0|0|2.65e-20|3.496|3,447.604|240.60|
|CC_PRM|30/30|100.0%|0.068|27.967|2,796.711|32.746|0|0|0|3.25e-20|2.398|2,831.855|179.77|
|LamirauxSmooth|30/30|100.0%|0.294|69.176|6,917.580|131.950|0|0|0|7.31e-21|7.847|7,057.377|597.21|
|LaumondRS|30/30|100.0%|0.162|32.092|3,209.184|28.830|0|0|0|6.88e-21|1.831|3,239.846|220.07|
|RTR_TTS|30/30|100.0%|0.016|15.717|1,571.676|23.342|0|0|0|1.40e-19|26.214|1,621.233|60.17|
|Sinusoid_RTR|30/30|100.0%|0.596|49.723|4,972.284|69.334|0|0|0|8.17e-22|17.624|5,059.241|399.81|
|BIAGT|1/1|100.0%|0.033|34.988|3,498.766|40.877|0|0|0|6.43e-21|1.223|3,540.865|249.81|
|BicchiTangents|1/1|100.0%|0.172|15.153|1,515.299|17.805|0|0|0|4.68e-20|2.366|1,535.471|51.69|
|BL_Dijkstra|1/1|100.0%|10.423|121.146|12,114.614|89.739|0|0|0|1,620,666.563|14.580|1,632,885.496|161,216.48|
|CPRM|30/30|100.0%|10.231|45.134|4,513.368|47.904|0|0|0|1.96e-21|131.514|4,692.786|363.61|
|DPGrid|1/1|100.0%|1.176|16.426|1,642.569|18.952|0|0|40,594.666|6.41e-22|72.702|42,328.889|4,081.77|
|GraphBellman|0/1|0.0%|18.277|—|—|—|—|—|—|—|—|—|—|
|HA_CG|1/1|100.0%|0.285|36.118|3,611.842|29.138|0|0|0|4.10e-09|8.164|3,649.144|260.51|
|HJBA|30/30|100.0%|0.187|26.257|2,625.695|31.817|0|0|0|4.99e-21|2.956|2,660.468|162.83|
|OSEHS|0/1|0.0%|97.031|—|—|—|—|—|—|—|—|—|—|
|RRTStarConnect|30/30|100.0%|0.017|25.698|2,569.820|28.092|0|0|0|2.73e-20|2.120|2,600.033|156.86|
|SmoothBiRRT|29/30|96.7%|9.732|40.863|4,086.310|50.504|0|0|0|6.88e-20|6.233|4,143.047|309.30|
|TEB|30/30|100.0%|12.348|25.840|2,584.005|24.027|0|0|0|1.62e-20|8.485|2,616.517|158.49|
|WGRRT|30/30|100.0%|2.207|43.386|4,338.628|49.744|0|0|0|4.26e-19|2.164|4,390.537|333.75|
|AnytimePSRO|1/1|100.0%|5.484|12.753|1,275.297|22.553|0|0|0|0|131.064|1,428.914|41.17|
|BOMP|1/1|100.0%|4.694|14.292|1,429.190|12.224|0|0|0|1.62e-23|18.501|1,459.915|44.23|
|DFTPAV_Path|1/1|100.0%|5.724|19.456|1,945.569|18.433|0|0|0|1.70e-20|4.063|1,968.065|94.43|
|DL_IAPS_PJSO|1/1|100.0%|11.201|35.824|3,582.425|12.360|0|0|5.49e-10|1.63e-20|1.069|3,595.855|255.24|
|Eta3|1/1|100.0%|24.168|12.001|1,200.064|17.600|0|0|0|4.41e-19|10.406|1,228.070|21.32|
|H_OBCA|1/1|100.0%|14.080|11.499|1,149.855|13.710|0|0|0|1.62e-23|1.479|1,165.044|15.10|
|HyperplaneOCP|1/1|100.0%|35.599|9.658|965.799|18.482|0|0|0|1.62e-23|34.085|1,018.366|0.61|
|IndirectOCP|1/1|100.0%|6.344|9.701|970.086|19.501|0|0|0|0|5,205.920|6,195.508|512.07|
|KinoDeform|30/30|100.0%|1.376|24.947|2,494.697|33.560|0|0|0|0|1.520|2,529.777|149.92|
|LIOM|1/1|100.0%|35.824|20.661|2,066.112|57.605|0|0|0|3.68e-10|119.469|2,243.186|121.61|
|PointPotentialOCP|1/1|100.0%|3.902|9.508|950.827|19.302|0|0|0|5.09e-22|42.096|1,012.225|0|
|RITP|1/1|100.0%|0.398|36.739|3,673.858|15.795|0|0|6.45e-21|1.68e-20|0.304|3,689.958|264.54|
|SE2_NMPC|1/1|100.0%|8.473|9.508|950.812|19.302|0|0|0|0|53.425|1,023.539|1.12|
|SLiFS|1/1|100.0%|8.562|24.081|2,408.100|20.863|0|0|0|1.62e-20|100.855|2,529.818|149.93|
|STC|0/1|0.0%|14.521|—|—|—|—|—|—|—|—|—|—|
|TDR_OBCA|1/1|100.0%|3.689|14.382|1,438.154|18.307|0|0|0|1.62e-23|71.368|1,527.830|50.94|
|TPCKC|1/1|100.0%|9.167|9.521|952.118|19.318|0|0|0|0|563.471|1,534.907|51.64|
|TriangleArea|1/1|100.0%|6.331|12.275|1,227.457|27.837|0|0|0|0|261.212|1,516.506|49.82|
|VPF|1/1|100.0%|7.936|15.500|1,550.043|15.965|0|0|0|0|8.915|1,574.923|55.59|
|GuidanceRules|0/1|0.0%|0.004|—|—|—|—|—|—|—|—|—|—|
|FeedbackParking|1/1|100.0%|4.359|46.167|4,616.679|60.590|0|0|8.38e-22|0|3,171.750|7,849.019|675.42|
|NeuralFieldParking|1/1|100.0%|5.069|33.581|3,358.136|41.250|0|0|0|2.06e-16|0.569|3,399.956|235.89|
|HOPE|30/30|100.0%|0.193|19.942|1,994.170|28.563|0|0|0|18,692.210|2.857|20,717.799|1,946.76|

[Case data](cases/Case03.mat) · [Plot data](figures/data/HA_CG_03_01.npz) · [Cost key](#the-seven-cost-terms) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-04)

### Case 04

**Angled · asymmetric mouth.** Two curbs bound an angled approach. The neighboring cars leave unequal clearance on the two sides of the entrance.

![Case 04. HA_CG vehicle footprints and signed reference and tracked speeds.](figures/case-04.png)

**Lowest cost 1,064.560** · IndirectOCP, trial 1. No contact was detected in either check for this run.

|Planner|Solved|Success|Plan s|Execution s|100T|Smooth|Open|Closed|Start|Goal|Track|Cost|Loss %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BiRRT_HC|30/30|100.0%|0.021|31.382|3,138.219|53.112|0|0|0|2.32e-20|9.199|3,200.530|200.64|
|BiRRT_HCR|30/30|100.0%|0.098|42.613|4,261.269|50.736|0|0|0|3.40e-20|3.772|4,315.777|305.40|
|CC_PRM|30/30|100.0%|0.143|36.926|3,692.626|41.744|0|0|0|7.69e-20|3.045|3,737.415|251.08|
|LamirauxSmooth|30/30|100.0%|0.363|157.253|15,725.252|316.273|0|0|2.53e-25|5.92e-21|11.076|16,052.601|1,407.91|
|LaumondRS|30/30|100.0%|0.098|24.443|2,444.253|26.269|0|0|0|9.48e-21|1.879|2,472.401|132.25|
|RTR_TTS|30/30|100.0%|0.034|14.339|1,433.902|18.587|0|0|0|1.32e-19|66.454|1,518.943|42.68|
|Sinusoid_RTR|30/30|100.0%|0.861|48.356|4,835.562|67.219|0|0|1.97e-22|1.97e-22|18.253|4,921.034|362.26|
|BIAGT|1/1|100.0%|0.083|50.613|5,061.251|59.820|0|0|0|4.34e-21|1.776|5,122.847|381.22|
|BicchiTangents|1/1|100.0%|0.167|21.911|2,191.075|24.567|0|0|0|3.89e-21|2.820|2,218.462|108.39|
|BL_Dijkstra|1/1|100.0%|8.753|97.375|9,737.469|78.037|0|0|0|216,195.284|13.017|226,023.806|21,131.66|
|CPRM|30/30|100.0%|9.909|44.673|4,467.345|49.250|0|0.052|0|3.77e-21|454.308|4,970.955|366.95|
|DPGrid|1/1|100.0%|2.011|17.049|1,704.937|19.290|0|0|787.213|0|114.564|2,626.005|146.68|
|GraphBellman|0/1|0.0%|40.567|—|—|—|—|—|—|—|—|—|—|
|HA_CG|1/1|100.0%|0.247|29.688|2,968.849|27.758|0|0|0|2.71e-09|9.085|3,005.692|182.34|
|HJBA|30/30|100.0%|0.179|27.469|2,746.917|29.545|0|0|0|3.41e-21|2.375|2,778.837|161.03|
|OSEHS|1/1|100.0%|5.110|23.685|2,368.454|26.207|0|0|0|8.40e-21|2.514|2,397.175|125.18|
|RRTStarConnect|30/30|100.0%|0.029|37.317|3,731.734|42.762|0|0|0|9.45e-20|4.099|3,778.595|254.94|
|SmoothBiRRT|29/30|96.7%|21.305|54.386|5,438.563|64.180|0|0|0|7.68e-20|8.682|5,511.425|417.72|
|TEB|30/30|100.0%|15.434|23.803|2,380.292|24.361|0|0|0|7.43e-22|8.232|2,412.885|126.66|
|WGRRT|30/30|100.0%|2.085|58.476|5,847.650|74.549|0|0|0|6.93e-20|2.812|5,925.011|456.57|
|AnytimePSRO|1/1|100.0%|4.277|13.239|1,323.948|23.674|0|0|0|0|155.451|1,503.074|41.19|
|BOMP|1/1|100.0%|11.899|15.112|1,511.224|12.262|0|0|0|0|16.218|1,539.704|44.63|
|DFTPAV_Path|1/1|100.0%|6.945|16.989|1,698.885|19.311|0|0|1.01e-24|4.01e-21|1.059|1,719.255|61.50|
|DL_IAPS_PJSO|1/1|100.0%|22.568|36.203|3,620.341|14.021|0|0|2.05e-21|4.60e-21|1.361|3,635.723|241.52|
|Eta3|1/1|100.0%|43.306|15.094|1,509.365|18.651|0|0|2.53e-25|3.64e-18|1.524|1,529.540|43.68|
|H_OBCA|1/1|100.0%|4.392|12.129|1,212.902|14.222|0|0|0|0|1.580|1,228.703|15.42|
|HyperplaneOCP|1/1|100.0%|4.792|10.267|1,026.665|19.813|0|0|0|0|33.650|1,080.128|1.46|
|IndirectOCP|1/1|100.0%|5.701|10.196|1,019.598|20.165|0|0|0|0|24.798|1,064.560|0|
|KinoDeform|30/30|100.0%|2.199|27.468|2,746.840|32.211|0|0|0|0|1.978|2,781.029|161.24|
|LIOM|1/1|100.0%|14.783|23.642|2,364.230|23.447|0|0|0|1.45e-10|90.083|2,477.760|132.75|
|PointPotentialOCP|0/1|0.0%|94.231|—|—|—|—|—|—|—|—|—|—|
|RITP|1/1|100.0%|0.298|43.766|4,376.644|18.667|0|0|4.16e-21|9.00e-21|0.255|4,395.566|312.90|
|SE2_NMPC|1/1|100.0%|53.849|10.094|1,009.426|21.149|0|0|0|0|83.271|1,113.846|4.63|
|SLiFS|1/1|100.0%|8.363|30.326|3,032.604|19.688|0|0|0|7.43e-22|89.496|3,141.788|195.13|
|STC|1/1|100.0%|5.927|15.413|1,541.343|55.503|0|0|0|0|151.400|1,748.246|64.22|
|TDR_OBCA|1/1|100.0%|7.980|14.619|1,461.899|21.344|0|0.010|0|1.62e-23|166.089|1,649.341|54.93|
|TPCKC|1/1|100.0%|73.482|10.120|1,012.031|20.882|0|0|0|0|298.292|1,331.205|25.05|
|TriangleArea|1/1|100.0%|1.885|13.165|1,316.524|24.957|0|0|0|0|137.143|1,478.624|38.90|
|VPF|1/1|100.0%|2.068|10.728|1,072.816|16.937|0|0|0|0|63.177|1,152.930|8.30|
|GuidanceRules|1/1|100.0%|0.011|16.597|1,659.732|20.408|0|0|0|4.93e-22|8.682|1,688.822|58.64|
|FeedbackParking|1/1|100.0%|6.000|84.830|8,483.048|133.100|0|0|1.01e-24|0|787.790|9,403.939|783.36|
|NeuralFieldParking|1/1|100.0%|6.193|38.718|3,871.779|44.990|0|0|0|1.92e-15|1.617|3,918.386|268.08|
|HOPE|29/30|96.7%|1.196|43.447|4,344.694|60.632|0|0|0|3.43e-05|4.060|4,409.386|314.20|

[Case data](cases/Case04.mat) · [Plot data](figures/data/HA_CG_04_01.npz) · [Cost key](#the-seven-cost-terms) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-05)

### Case 05

**Irregular · four-car pocket.** Four parked vehicles form an irregular pocket. The planner must find a way into the opening while reserving room to align the body.

![Case 05. HA_CG vehicle footprints and signed reference and tracked speeds.](figures/case-05.png)

**Lowest cost 989.576** · HyperplaneOCP, trial 1. No contact was detected in either check for this run.

|Planner|Solved|Success|Plan s|Execution s|100T|Smooth|Open|Closed|Start|Goal|Track|Cost|Loss %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BiRRT_HC|30/30|100.0%|0.020|27.194|2,719.411|42.751|0|0|0|3.74e-20|8.664|2,770.826|180.00|
|BiRRT_HCR|30/30|100.0%|0.076|38.025|3,802.460|47.947|0|0|0|3.56e-20|4.042|3,854.449|289.50|
|CC_PRM|30/30|100.0%|0.326|39.349|3,934.862|49.810|0|0|0|8.82e-20|2.784|3,987.456|302.95|
|LamirauxSmooth|30/30|100.0%|0.745|115.079|11,507.926|223.671|0|0|0|3.02e-21|13.744|11,745.341|1,086.91|
|LaumondRS|30/30|100.0%|0.532|32.335|3,233.543|30.167|0|0|0|6.52e-21|0.972|3,264.682|229.91|
|RTR_TTS|27/30|90.0%|2.102|234.864|23,486.425|206.318|0|0|0|1.59e-17|1,506.591|25,199.335|2,446.48|
|Sinusoid_RTR|8/30|26.7%|5.120|123.987|12,398.736|333.628|0|0|2.53e-25|6.39e-22|170.107|12,902.471|1,203.84|
|BIAGT|1/1|100.0%|0.026|47.978|4,797.825|49.287|0|0|0|1.54e-21|1.247|4,848.359|389.94|
|BicchiTangents|1/1|100.0%|0.171|22.032|2,203.230|33.718|0|0|0|1.58e-20|0.524|2,237.472|126.10|
|BL_Dijkstra|1/1|100.0%|17.717|32.507|3,250.739|30.619|0|0|0|2,452,526.857|1.813|2,455,810.028|248,067.81|
|CPRM|27/30|90.0%|16.392|39.578|3,957.773|37.551|0|0|0|1.05e-21|211.584|4,206.909|325.12|
|DPGrid|1/1|100.0%|34.303|25.195|2,519.469|24.343|0|0|38,807.867|0|77.626|41,429.305|4,086.57|
|GraphBellman|0/1|0.0%|33.461|—|—|—|—|—|—|—|—|—|—|
|HA_CG|1/1|100.0%|1.426|62.136|6,213.589|43.076|0|0|0|2.02e-09|3.896|6,260.561|532.65|
|HJBA|30/30|100.0%|0.189|29.461|2,946.088|35.083|0|0|0|3.77e-21|2.134|2,983.304|201.47|
|OSEHS|1/1|100.0%|0.099|19.751|1,975.144|22.531|0|0|0|6.73e-21|1.384|1,999.060|102.01|
|RRTStarConnect|30/30|100.0%|0.035|28.742|2,874.229|34.939|0|0|0|1.58e-19|2.784|2,911.951|194.26|
|SmoothBiRRT|17/30|56.7%|56.871|39.186|3,918.588|45.081|0|0|0|5.26e-19|5.202|3,968.871|301.07|
|TEB|30/30|100.0%|15.615|43.032|4,303.182|31.775|0|0|0|9.04e-22|23.075|4,358.032|340.39|
|WGRRT|30/30|100.0%|2.660|50.909|5,090.850|64.297|0|0|0|1.89e-19|1.812|5,156.959|421.13|
|AnytimePSRO|1/1|100.0%|5.590|17.937|1,793.732|16.704|0|0|0|0|154.233|1,964.669|98.54|
|BOMP|1/1|100.0%|5.585|14.290|1,429.047|11.598|0|0|0|1.01e-24|22.699|1,463.344|47.88|
|DFTPAV_Path|1/1|100.0%|11.461|23.930|2,392.950|20.570|0|0|0|1.57e-21|1.661|2,415.182|144.06|
|DL_IAPS_PJSO|1/1|100.0%|14.532|31.247|3,124.691|12.909|0|0|5.90e-19|1.35e-21|1.170|3,138.769|217.18|
|Eta3|1/1|100.0%|21.195|11.250|1,125.044|17.086|0|0|0|2.86e-17|4.238|1,146.368|15.84|
|H_OBCA|1/1|100.0%|9.936|11.086|1,108.553|13.999|0|0|0|4.05e-24|1.346|1,123.898|13.57|
|HyperplaneOCP|1/1|100.0%|12.599|9.325|932.512|18.510|0|0|0|1.01e-24|38.555|989.576|0|
|IndirectOCP|1/1|100.0%|28.875|9.836|983.626|24.644|0|0|0|0|11,145.445|12,153.715|1,128.17|
|KinoDeform|29/30|96.7%|4.049|27.590|2,759.035|42.380|0|0|0|0|1.723|2,803.138|183.27|
|LIOM|1/1|100.0%|11.498|48.197|4,819.685|146.472|0|0|0|1.40e-10|265.851|5,232.007|428.71|
|PointPotentialOCP|0/1|0.0%|94.195|—|—|—|—|—|—|—|—|—|—|
|RITP|1/1|100.0%|1.037|24.700|2,470.039|11.728|0|0|3.96e-21|6.73e-21|0.724|2,482.491|150.86|
|SE2_NMPC|1/1|100.0%|45.818|9.193|919.350|19.136|0|0|0|0|145.092|1,083.578|9.50|
|SLiFS|1/1|100.0%|12.234|47.929|4,792.896|46.910|0|0|0|9.04e-22|226.093|5,065.899|411.93|
|STC|1/1|100.0%|5.756|35.133|3,513.254|50.030|0|0|0|4.05e-24|251.792|3,815.076|285.53|
|TDR_OBCA|1/1|100.0%|5.133|15.688|1,568.766|19.490|0|0|0|4.05e-24|131.734|1,719.991|73.81|
|TPCKC|1/1|100.0%|12.942|9.246|924.575|18.841|0|0|0|0|472.617|1,416.032|43.09|
|TriangleArea|1/1|100.0%|3.166|18.821|1,882.135|29.387|0|0|0|0|168.329|2,079.851|110.18|
|VPF|1/1|100.0%|5.245|14.209|1,420.888|24.465|0|0|0|0|70.167|1,515.520|53.15|
|GuidanceRules|1/1|100.0%|0.037|16.313|1,631.308|20.146|3.691|2.152|0|5.59e-22|14.855|1,672.152|68.98|
|FeedbackParking|0/1|0.0%|3.730|—|—|—|—|—|—|—|—|—|—|
|NeuralFieldParking|1/1|100.0%|6.581|38.214|3,821.422|34.035|0|0|0|8.72e-09|0.828|3,856.285|289.69|
|HOPE|30/30|100.0%|0.176|25.013|2,501.258|31.707|0|0|0|3,692.385|1.104|6,226.455|529.20|

[Case data](cases/Case05.mat) · [Plot data](figures/data/HA_CG_05_01.npz) · [Cost key](#the-seven-cost-terms) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-06)

### Case 06

**Twin pillars · staggered bay entrance.** Two staggered pillars constrain the entrance between parked cars. The vehicle must clear both pillars before it settles against the back wall.

![Case 06. HA_CG vehicle footprints and signed reference and tracked speeds.](figures/case-06.png)

**Lowest cost 1,077.438** · HyperplaneOCP, trial 1. No contact was detected in either check for this run.

|Planner|Solved|Success|Plan s|Execution s|100T|Smooth|Open|Closed|Start|Goal|Track|Cost|Loss %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BiRRT_HC|30/30|100.0%|0.028|35.835|3,583.515|61.378|0.006|3.65e-04|0|2.43e-20|12.278|3,657.177|239.43|
|BiRRT_HCR|30/30|100.0%|0.079|42.098|4,209.832|57.043|0|0|0|3.12e-20|4.972|4,271.847|296.48|
|CC_PRM|30/30|100.0%|0.137|36.497|3,649.734|45.867|0|0|0|5.55e-20|3.603|3,699.203|243.33|
|LamirauxSmooth|30/30|100.0%|6.862|144.661|14,466.096|281.121|0|0|0|1.36e-21|10.870|14,758.088|1,269.74|
|LaumondRS|30/30|100.0%|6.619|44.793|4,479.350|40.514|0|0|0|8.56e-21|2.025|4,521.889|319.69|
|RTR_TTS|30/30|100.0%|0.026|17.546|1,754.562|28.884|0|0|0|8.29e-20|32.498|1,815.943|68.54|
|Sinusoid_RTR|13/30|43.3%|3.979|89.840|8,983.993|137.983|0|0|1.60e-23|6.15e-21|33.919|9,155.895|749.78|
|BIAGT|1/1|100.0%|0.447|58.156|5,815.642|54.908|0|0|0|3.11e-22|1.787|5,872.337|445.03|
|BicchiTangents|1/1|100.0%|0.194|22.954|2,295.434|25.203|0|0|0|6.27e-21|3.822|2,324.459|115.74|
|BL_Dijkstra|1/1|100.0%|18.614|48.422|4,842.178|38.297|0|0|0|2,682,265.949|2.021|2,687,148.445|249,301.66|
|CPRM|30/30|100.0%|10.789|50.870|5,086.995|51.412|0|0|0|2.10e-21|207.949|5,346.357|396.21|
|DPGrid|1/1|100.0%|4.309|30.774|3,077.437|33.105|0|0|67,879.949|0|146.869|71,137.360|6,502.45|
|GraphBellman|1/1|100.0%|22.179|41.922|4,192.227|37.751|0|0|0|2,178,281.456|1.564|2,182,512.998|202,465.05|
|HA_CG|1/1|100.0%|7.312|87.195|8,719.537|63.064|0|0|0|1.73e-09|5.472|8,788.073|715.65|
|HJBA|30/30|100.0%|0.270|31.247|3,124.712|38.738|0|0|0|6.41e-21|3.371|3,166.820|193.92|
|OSEHS|0/1|0.0%|97.021|—|—|—|—|—|—|—|—|—|—|
|RRTStarConnect|30/30|100.0%|0.043|37.734|3,773.435|46.599|0|0|0|2.29e-20|3.274|3,823.307|254.85|
|SmoothBiRRT|24/30|80.0%|42.883|39.182|3,918.211|45.894|0|0|0|4.36e-19|5.287|3,969.392|268.41|
|TEB|30/30|100.0%|48.935|54.595|5,459.519|42.996|0|0|0|1.11e-20|26.157|5,528.672|413.13|
|WGRRT|30/30|100.0%|2.584|57.019|5,701.852|61.604|0|0|0|2.13e-19|2.872|5,766.328|435.19|
|AnytimePSRO|1/1|100.0%|21.860|16.892|1,689.150|16.363|0|0|0|0|158.971|1,864.485|73.05|
|BOMP|1/1|100.0%|16.675|16.311|1,631.120|11.970|0|0.001|0|0|21.818|1,664.909|54.52|
|DFTPAV_Path|1/1|100.0%|16.442|25.959|2,595.873|28.725|0|0|0|4.60e-20|4.593|2,629.191|144.02|
|DL_IAPS_PJSO|1/1|100.0%|9.727|46.004|4,600.411|17.628|0|0|2.88e-18|4.79e-20|2.075|4,620.114|328.81|
|Eta3|1/1|100.0%|44.468|13.467|1,346.739|23.777|0|0|6.32e-24|4.35e-18|4.017|1,374.533|27.57|
|H_OBCA|1/1|100.0%|38.292|12.213|1,221.312|14.134|0|0|0|1.62e-23|1.666|1,237.112|14.82|
|HyperplaneOCP|1/1|100.0%|46.066|10.430|1,043.025|18.755|0|0|0|1.62e-23|15.658|1,077.438|0|
|IndirectOCP|0/1|0.0%|30.599|—|—|—|—|—|—|—|—|—|—|
|KinoDeform|30/30|100.0%|3.854|35.723|3,572.293|47.745|0|0|0|0|2.332|3,622.370|236.20|
|LIOM|1/1|100.0%|20.196|53.137|5,313.682|100.607|0|0|0|5.97e-11|328.940|5,743.229|433.04|
|PointPotentialOCP|1/1|100.0%|47.561|10.291|1,029.088|20.448|0|0|0|9.86e-23|41.611|1,091.146|1.27|
|RITP|1/1|100.0%|6.782|32.809|3,280.930|18.466|0|0|1.01e-21|5.42e-20|0.822|3,300.218|206.30|
|SE2_NMPC|0/1|0.0%|98.740|—|—|—|—|—|—|—|—|—|—|
|SLiFS|1/1|100.0%|15.647|59.281|5,928.057|23.073|0|0|0|1.11e-20|380.399|6,331.530|487.65|
|STC|1/1|100.0%|13.766|37.034|3,703.392|40.487|0|0|0|1.62e-23|408.666|4,152.545|285.41|
|TDR_OBCA|1/1|100.0%|49.343|20.853|2,085.338|19.315|0|0|0|1.62e-23|127.180|2,231.834|107.14|
|TPCKC|1/1|100.0%|53.741|11.911|1,191.139|15.630|0|0|0|0|43.629|1,250.398|16.05|
|TriangleArea|1/1|100.0%|14.519|18.199|1,819.887|25.435|0|0|0|0|164.609|2,009.931|86.55|
|VPF|1/1|100.0%|17.685|23.126|2,312.583|33.700|0|0|0|0|44.316|2,390.599|121.88|
|GuidanceRules|0/1|0.0%|0.002|—|—|—|—|—|—|—|—|—|—|
|FeedbackParking|0/1|0.0%|7.971|—|—|—|—|—|—|—|—|—|—|
|NeuralFieldParking|1/1|100.0%|5.185|37.827|3,782.745|44.112|0|0|0|1.08e-14|1.667|3,828.524|255.34|
|HOPE|30/30|100.0%|0.246|30.314|3,031.387|42.111|0|0|0|6,346.834|1.649|9,421.981|774.48|

[Case data](cases/Case06.mat) · [Plot data](figures/data/HA_CG_06_01.npz) · [Cost key](#the-seven-cost-terms) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-07)

### Case 07

**End bay · wall and side row.** A wall and a row of vehicles border an end bay. This local layout retains five parked vehicles and one wall from TPCAP case 17.

![Case 07. HA_CG vehicle footprints and signed reference and tracked speeds.](figures/case-07.png)

**Lowest cost 925.905** · HyperplaneOCP, trial 1. No contact was detected in either check for this run.

|Planner|Solved|Success|Plan s|Execution s|100T|Smooth|Open|Closed|Start|Goal|Track|Cost|Loss %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BiRRT_HC|30/30|100.0%|0.009|13.749|1,374.877|22.632|0|0|0|1.64e-21|2.894|1,400.404|51.25|
|BiRRT_HCR|30/30|100.0%|0.178|42.121|4,212.059|55.298|0|0|0|0.001|4.283|4,271.641|361.35|
|CC_PRM|30/30|100.0%|0.097|26.152|2,615.239|32.280|0|0|0|9.743|1.674|2,658.936|187.17|
|LamirauxSmooth|30/30|100.0%|0.262|97.911|9,791.069|189.317|0|0|0|3.74e-21|6.541|9,986.928|978.61|
|LaumondRS|30/30|100.0%|0.064|18.023|1,802.275|20.390|0|0|0|1.25e-21|4.660|1,827.325|97.36|
|RTR_TTS|30/30|100.0%|0.018|27.436|2,743.632|28.937|0|0|0|8.31e-19|121.030|2,893.598|212.52|
|Sinusoid_RTR|30/30|100.0%|1.047|62.630|6,263.042|91.494|0|0|0|5.11e-22|23.897|6,378.432|588.89|
|BIAGT|1/1|100.0%|0.017|28.943|2,894.269|36.078|0|0|0|4.98e-20|1.381|2,931.728|216.63|
|BicchiTangents|1/1|100.0%|0.179|20.586|2,058.560|27.575|0|0|0|1.12e-20|2.749|2,088.884|125.60|
|BL_Dijkstra|1/1|100.0%|25.113|236.173|23,617.336|165.485|0|0|0|241,292.601|8.258|265,083.681|28,529.68|
|CPRM|30/30|100.0%|12.394|19.285|1,928.481|20.778|0|0|0|7.72e-21|852.634|2,801.893|202.61|
|DPGrid|1/1|100.0%|2.594|23.447|2,344.706|31.003|0|0|26,703.132|1.97e-23|189.967|29,268.808|3,061.10|
|GraphBellman|0/1|0.0%|26.399|—|—|—|—|—|—|—|—|—|—|
|HA_CG|1/1|100.0%|0.726|32.449|3,244.859|35.972|0|0|0|5.74e-10|10.283|3,291.115|255.45|
|HJBA|30/30|100.0%|0.179|28.093|2,809.323|36.130|0|0|0|8.59e-21|2.780|2,848.233|207.62|
|OSEHS|1/1|100.0%|0.277|26.893|2,689.346|36.269|0|0|0|2.58e-21|2.401|2,728.016|194.63|
|RRTStarConnect|30/30|100.0%|0.040|30.461|3,046.062|40.453|0|0|0|1.10e-20|3.586|3,090.102|233.74|
|SmoothBiRRT|27/30|90.0%|36.560|53.016|5,301.554|62.385|0|0|0|1.96e-20|8.900|5,372.838|480.28|
|TEB|30/30|100.0%|19.055|18.927|1,892.715|19.743|0|0|0|3.74e-21|5.514|1,917.971|107.15|
|WGRRT|30/30|100.0%|2.731|43.046|4,304.572|52.512|0|0|0|5.10e-20|3.424|4,360.508|370.95|
|AnytimePSRO|1/1|100.0%|5.507|10.653|1,065.267|14.039|0|0|0|0|70.939|1,150.245|24.23|
|BOMP|1/1|100.0%|6.687|13.379|1,337.883|11.563|0|0|0|1.62e-23|7.247|1,356.693|46.53|
|DFTPAV_Path|1/1|100.0%|8.014|13.392|1,339.227|15.987|0|0|0|4.47e-21|15.861|1,371.075|48.08|
|DL_IAPS_PJSO|1/1|100.0%|88.295|33.546|3,354.610|12.495|0|0|4.38e-20|5.76e-21|0.913|3,368.018|263.75|
|Eta3|1/1|100.0%|21.546|11.946|1,194.649|15.862|0|0|0|1.10e-17|2.821|1,213.333|31.04|
|H_OBCA|1/1|100.0%|8.889|10.675|1,067.496|12.057|0|0|0|0|1.279|1,080.833|16.73|
|HyperplaneOCP|1/1|100.0%|6.824|8.782|878.211|16.313|0|0|0|0|31.381|925.905|0|
|IndirectOCP|1/1|100.0%|12.108|9.916|991.586|22.712|0|1.373|0|0|148,862.251|149,877.923|16,087.18|
|KinoDeform|30/30|100.0%|2.886|32.004|3,200.370|47.074|0|0|0|6.56e-25|2.265|3,249.709|250.98|
|LIOM|1/1|100.0%|72.583|22.818|2,281.847|63.392|0|0|0|13.390|108.371|2,467.000|166.44|
|PointPotentialOCP|1/1|100.0%|10.661|8.947|894.714|21.821|0|0|0|3.17e-21|81.130|997.665|7.75|
|RITP|1/1|100.0%|0.135|20.719|2,071.873|11.537|0|0|1.37e-21|5.80e-21|0.611|2,084.022|125.08|
|SE2_NMPC|1/1|100.0%|13.854|8.947|894.698|21.822|0|0|0|0|98.600|1,015.120|9.64|
|SLiFS|1/1|100.0%|29.425|27.154|2,715.379|32.368|0|0|0|3.74e-21|118.647|2,866.394|209.58|
|STC|1/1|100.0%|5.718|20.988|2,098.818|56.643|0|0|0|0|148.989|2,304.451|148.89|
|TDR_OBCA|1/1|100.0%|60.395|13.738|1,373.826|24.124|0|0|0|1.10e-16|198.978|1,596.927|72.47|
|TPCKC|1/1|100.0%|5.727|8.953|895.292|21.810|0|0|0|0|1,185.798|2,102.900|127.12|
|TriangleArea|1/1|100.0%|3.172|10.671|1,067.068|14.437|0|0|0|0|69.524|1,151.028|24.31|
|VPF|1/1|100.0%|5.525|12.195|1,219.536|14.860|0|0|0|0|10.671|1,245.067|34.47|
|GuidanceRules|0/1|0.0%|0.002|—|—|—|—|—|—|—|—|—|—|
|FeedbackParking|0/1|0.0%|0.043|—|—|—|—|—|—|—|—|—|—|
|NeuralFieldParking|1/1|100.0%|5.276|29.123|2,912.326|36.538|0|0|0|5.06e-10|2.870|2,951.735|218.79|
|HOPE|29/30|96.7%|1.255|28.881|2,888.149|46.189|0|1.18e-04|0|16,316.255|3.905|19,254.498|1,979.53|

[Case data](cases/Case07.mat) · [Plot data](figures/data/HA_CG_07_01.npz) · [Cost key](#the-seven-cost-terms) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-08)

### Case 08

**Post enclosure · protected parking pocket.** Six separate posts surround the pocket. The gaps remain open, so the path of a vehicle corner matters as much as the rear-axle path.

![Case 08. HA_CG vehicle footprints and signed reference and tracked speeds.](figures/case-08.png)

**Lowest cost 1,311.918** · HyperplaneOCP, trial 1. No contact was detected in either check for this run.

|Planner|Solved|Success|Plan s|Execution s|100T|Smooth|Open|Closed|Start|Goal|Track|Cost|Loss %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BiRRT_HC|30/30|100.0%|0.017|31.998|3,199.813|52.707|0|0|0|2.02e-20|9.137|3,261.657|148.62|
|BiRRT_HCR|30/30|100.0%|0.055|44.238|4,423.840|60.008|0|0|0|3.43e-20|5.083|4,488.931|242.17|
|CC_PRM|30/30|100.0%|0.099|36.594|3,659.434|47.812|0|0|0|4.36e-20|2.945|3,710.190|182.81|
|LamirauxSmooth|30/30|100.0%|0.542|84.045|8,404.475|150.025|0|0|0|2.23e-20|17.321|8,571.822|553.38|
|LaumondRS|30/30|100.0%|0.374|25.966|2,596.594|31.378|0|0|0|1.05e-20|1.941|2,629.912|100.46|
|RTR_TTS|30/30|100.0%|0.041|39.125|3,912.521|19.427|0|0|0|8.37e-19|54.550|3,986.498|203.87|
|Sinusoid_RTR|6/30|20.0%|2.111|100.215|10,021.494|172.659|0|0|5.00e-23|4.64e-22|45.111|10,239.264|680.48|
|BIAGT|0/1|0.0%|97.059|—|—|—|—|—|—|—|—|—|—|
|BicchiTangents|1/1|100.0%|0.190|28.478|2,847.819|34.561|0|0|0|1.27e-20|2.516|2,884.897|119.90|
|BL_Dijkstra|1/1|100.0%|12.509|103.439|10,343.867|85.291|0|0|0|1,080,012.156|14.880|1,090,456.195|83,019.23|
|CPRM|30/30|100.0%|8.883|63.010|6,301.031|66.282|0|0|0|1.30e-21|254.322|6,621.635|404.73|
|DPGrid|1/1|100.0%|28.893|29.589|2,958.855|41.257|0|0|47,005.980|0|2,273.536|52,279.629|3,884.98|
|GraphBellman|0/1|0.0%|18.130|—|—|—|—|—|—|—|—|—|—|
|HA_CG|1/1|100.0%|1.072|31.383|3,138.259|39.361|0|0|0|1.51e-07|17.918|3,195.538|143.58|
|HJBA|30/30|100.0%|0.369|41.388|4,138.795|51.431|0|0|0|5.03e-21|2.343|4,192.569|219.58|
|OSEHS|1/1|100.0%|11.883|28.664|2,866.419|34.486|0|0|0|2.35e-21|2.342|2,903.248|121.30|
|RRTStarConnect|30/30|100.0%|0.053|35.174|3,517.432|50.550|0|0|0|8.13e-21|3.614|3,571.596|172.24|
|SmoothBiRRT|30/30|100.0%|9.359|42.553|4,255.256|58.169|0|0|0|1.30e-20|7.472|4,320.898|229.36|
|TEB|30/30|100.0%|19.685|26.298|2,629.827|36.610|0|0|0|5.77e-21|13.161|2,679.598|104.25|
|WGRRT|30/30|100.0%|0.116|45.018|4,501.786|60.206|0|0|0|7.02e-21|3.534|4,565.527|248.00|
|AnytimePSRO|1/1|100.0%|10.219|14.130|1,412.972|30.327|0|0|0|0|225.413|1,668.712|27.20|
|BOMP|1/1|100.0%|8.104|18.681|1,868.119|24.655|0|0|0|0|61.012|1,953.786|48.93|
|DFTPAV_Path|1/1|100.0%|18.740|41.997|4,199.720|37.279|0|0|0|1.02e-20|7.163|4,244.162|223.51|
|DL_IAPS_PJSO|1/1|100.0%|7.497|50.561|5,056.060|28.172|0|0|1.18e-20|7.12e-21|4.869|5,089.102|287.91|
|Eta3|0/1|0.0%|95.782|—|—|—|—|—|—|—|—|—|—|
|H_OBCA|1/1|100.0%|14.762|15.792|1,579.217|20.566|0|0.015|0|0|16.354|1,616.151|23.19|
|HyperplaneOCP|1/1|100.0%|44.582|12.641|1,264.092|31.811|0|0|0|2.53e-25|16.014|1,311.918|0|
|IndirectOCP|0/1|0.0%|38.928|—|—|—|—|—|—|—|—|—|—|
|KinoDeform|29/30|96.7%|3.965|42.438|4,243.830|68.984|0|0|0|0|2.362|4,315.176|228.92|
|LIOM|1/1|100.0%|11.954|24.879|2,487.870|44.486|0|0|0|1.59e-10|123.463|2,655.819|102.44|
|PointPotentialOCP|0/1|0.0%|94.756|—|—|—|—|—|—|—|—|—|—|
|RITP|1/1|100.0%|0.537|49.027|4,902.712|29.596|0|0|1.82e-21|6.98e-21|0.421|4,932.729|275.99|
|SE2_NMPC|0/1|0.0%|92.445|—|—|—|—|—|—|—|—|—|—|
|SLiFS|1/1|100.0%|8.564|32.435|3,243.514|29.096|0|0|0|5.77e-21|149.507|3,422.116|160.85|
|STC|1/1|100.0%|7.791|14.957|1,495.682|34.385|0|0|0|0|746.729|2,276.797|73.55|
|TDR_OBCA|1/1|100.0%|40.398|23.897|2,389.715|27.367|0|0|0|9.10e-24|891.203|3,308.285|152.17|
|TPCKC|1/1|100.0%|34.814|13.098|1,309.775|37.869|0|0|0|0|3,060.695|4,408.338|236.02|
|TriangleArea|1/1|100.0%|7.163|14.107|1,410.720|31.404|0|0|0|0|141.147|1,583.272|20.68|
|VPF|1/1|100.0%|9.256|19.328|1,932.831|24.695|0|0|0|0|416.375|2,373.901|80.95|
|GuidanceRules|1/1|100.0%|0.021|17.013|1,701.261|21.263|85.366|8.276|0|2.15e-21|2.502|1,818.668|38.63|
|FeedbackParking|0/1|0.0%|12.986|—|—|—|—|—|—|—|—|—|—|
|NeuralFieldParking|1/1|100.0%|3.138|30.217|3,021.725|35.426|0|0|0|5.27e-18|1.337|3,058.489|133.13|
|HOPE|30/30|100.0%|0.191|30.066|3,006.647|45.140|0|0|0|9,338.319|3.482|12,393.587|844.69|

[Case data](cases/Case08.mat) · [Plot data](figures/data/HA_CG_08_01.npz) · [Cost key](#the-seven-cost-terms) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-09)

### Case 09

**Pillar choice · two-sided parking approach.** A pillar interrupts the approach to a curbside slot. The open apron allows approaches on either side of the pillar.

![Case 09. HA_CG vehicle footprints and signed reference and tracked speeds.](figures/case-09.png)

**Lowest cost 1,891.996** · GuidanceRules, trial 1. This run had contact at 129/426 submitted poses and 2,740/18,420 executed frames. **Lowest cost with no detected contact 2,315.783** · BiRRT_HCR, trial 20.

|Planner|Solved|Success|Plan s|Execution s|100T|Smooth|Open|Closed|Start|Goal|Track|Cost|Loss %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BiRRT_HC|30/30|100.0%|0.035|39.657|3,965.678|65.175|0|0|0|5.42e-20|12.138|4,042.992|113.69|
|BiRRT_HCR|30/30|100.0%|0.120|55.863|5,586.277|71.908|0|0|0|4.84e-20|7.902|5,666.088|199.48|
|CC_PRM|30/30|100.0%|0.224|47.761|4,776.120|57.105|0|0|0|5.39e-20|4.094|4,837.319|155.67|
|LamirauxSmooth|30/30|100.0%|36.830|61.471|6,147.118|166.254|0|0|0|4.51e-21|13.333|6,326.705|234.39|
|LaumondRS|30/30|100.0%|23.065|72.704|7,270.350|70.956|0|0|0|5.49e-21|1.160|7,342.466|288.08|
|RTR_TTS|20/30|66.7%|6.867|213.575|21,357.493|222.306|0|0.001|0|3.58e-14|3,037.470|24,617.269|1,201.13|
|Sinusoid_RTR|9/30|30.0%|4.119|137.470|13,747.010|265.379|0|0|2.28e-23|1.40e-22|89.946|14,102.334|645.37|
|BIAGT|1/1|100.0%|12.522|65.640|6,563.985|79.710|0|0|0|1.23e-21|1.002|6,644.696|251.20|
|BicchiTangents|1/1|100.0%|0.228|30.424|3,042.434|30.557|0|0|0|5.63e-21|0.662|3,073.653|62.46|
|BL_Dijkstra|1/1|100.0%|21.489|43.638|4,363.760|40.311|0|0|0|1,673,541.016|1.577|1,677,946.664|88,586.60|
|CPRM|30/30|100.0%|20.499|60.846|6,084.602|63.957|0|0|0|1.67e-21|197.967|6,346.526|235.44|
|DPGrid|1/1|100.0%|35.196|22.926|2,292.604|25.434|0|0|4,234.518|1.97e-23|76.817|6,629.373|250.39|
|GraphBellman|0/1|0.0%|24.367|—|—|—|—|—|—|—|—|—|—|
|HA_CG|1/1|100.0%|24.070|93.895|9,389.488|86.070|0|0|0|4.58e-10|2.058|9,477.616|400.93|
|HJBA|30/30|100.0%|3.502|52.113|5,211.299|49.481|0|0|0|5.33e-21|1.462|5,262.242|178.13|
|OSEHS|1/1|100.0%|4.682|34.401|3,440.128|39.056|0|0|0|5.68e-21|2.320|3,481.504|84.01|
|RRTStarConnect|30/30|100.0%|0.077|54.025|5,402.474|65.521|0|0|0|1.58e-17|5.691|5,473.686|189.31|
|SmoothBiRRT|23/30|76.7%|40.837|54.970|5,496.978|70.804|0|0|0|1.63e-20|9.655|5,577.437|194.79|
|TEB|30/30|100.0%|46.238|59.210|5,921.026|61.808|0|0|0|6.02e-21|45.408|6,028.241|218.62|
|WGRRT|30/30|100.0%|0.826|66.574|6,657.390|91.228|0|0|0|4.17e-19|2.933|6,751.551|256.85|
|AnytimePSRO|1/1|100.0%|29.063|32.213|3,221.334|29.899|0|0.260|0|0|526.693|3,778.186|99.69|
|BOMP|1/1|100.0%|30.404|29.020|2,902.024|26.949|0|0.553|0|0|1,299.056|4,228.583|123.50|
|DFTPAV_Path|1/1|100.0%|46.172|39.642|3,964.213|49.479|0.750|0.058|4.05e-24|2.28e-21|2.478|4,016.978|112.31|
|DL_IAPS_PJSO|1/1|100.0%|70.550|62.754|6,275.354|39.693|0|0|1.14e-20|7.01e-21|6.261|6,321.308|234.11|
|Eta3|0/1|0.0%|120.047|—|—|—|—|—|—|—|—|—|—|
|H_OBCA|1/1|100.0%|34.367|24.887|2,488.742|26.325|0|0.021|0|4.05e-24|11.345|2,526.433|33.53|
|HyperplaneOCP|0/1|0.0%|114.273|—|—|—|—|—|—|—|—|—|—|
|IndirectOCP|0/1|0.0%|69.154|—|—|—|—|—|—|—|—|—|—|
|KinoDeform|29/30|96.7%|5.681|37.407|3,740.655|55.234|0|0|0|6.79e-25|2.478|3,798.367|100.76|
|LIOM|1/1|100.0%|63.041|97.390|9,739.018|286.904|0|3.06e-04|0|3.23e-10|1,881.934|11,907.857|529.38|
|PointPotentialOCP|0/1|0.0%|125.619|—|—|—|—|—|—|—|—|—|—|
|RITP|1/1|100.0%|23.648|61.116|6,111.595|40.745|0|0.003|9.35e-22|3.81e-21|0.808|6,153.150|225.22|
|SE2_NMPC|0/1|0.0%|115.058|—|—|—|—|—|—|—|—|—|—|
|SLiFS|1/1|100.0%|37.575|62.357|6,235.729|71.979|0|0.002|0|6.02e-21|527.236|6,834.946|261.26|
|STC|1/1|100.0%|33.365|44.157|4,415.688|99.891|0|0|0|4.05e-24|525.664|5,041.243|166.45|
|TDR_OBCA|0/1|0.0%|114.635|—|—|—|—|—|—|—|—|—|—|
|TPCKC|0/1|0.0%|105.647|—|—|—|—|—|—|—|—|—|—|
|TriangleArea|1/1|100.0%|24.646|33.249|3,324.863|60.613|0|0.064|0|0|647.975|4,033.515|113.19|
|VPF|1/1|100.0%|28.555|30.856|3,085.606|31.977|0|0|0|0|65.704|3,183.286|68.25|
|GuidanceRules|1/1|100.0%|0.018|18.348|1,834.845|20.100|30.282|1.488|0|2.53e-21|5.282|1,891.996|0|
|FeedbackParking|0/1|0.0%|0.168|—|—|—|—|—|—|—|—|—|—|
|NeuralFieldParking|1/1|100.0%|8.127|63.772|6,377.177|95.243|0|0|0|1.48e-16|2.270|6,474.690|242.21|
|HOPE|30/30|100.0%|3.945|717.494|71,749.441|1,848.217|0|1.49e-04|0|4,998.486|379.102|78,975.247|4,074.18|

[Case data](cases/Case09.mat) · [Plot data](figures/data/HA_CG_09_01.npz) · [Cost key](#the-seven-cost-terms) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-10)

### Case 10

**Wall-side bay · parking at aisle end.** A side wall bounds the bay at the end of the aisle. The goal leaves about 0.51 m behind the vehicle at the back wall.

![Case 10. HA_CG vehicle footprints and signed reference and tracked speeds.](figures/case-10.png)

**Lowest cost 1,308.480** · IndirectOCP, trial 1. No contact was detected in either check for this run.

|Planner|Solved|Success|Plan s|Execution s|100T|Smooth|Open|Closed|Start|Goal|Track|Cost|Loss %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BiRRT_HC|30/30|100.0%|0.039|55.815|5,581.461|93.069|0|0|0|1.01e-19|17.504|5,692.034|335.01|
|BiRRT_HCR|30/30|100.0%|0.158|71.390|7,139.035|91.310|0|0|0|1.06e-19|7.997|7,238.342|453.19|
|CC_PRM|30/30|100.0%|0.461|53.250|5,324.975|62.688|0|0|0|2.83e-19|4.758|5,392.422|312.11|
|LamirauxSmooth|30/30|100.0%|15.891|55.858|5,585.783|102.085|0|0|2.53e-25|6.77e-21|9.070|5,696.937|335.39|
|LaumondRS|30/30|100.0%|15.777|32.397|3,239.656|30.182|0|0|0|2.16e-20|1.632|3,271.470|150.02|
|RTR_TTS|30/30|100.0%|0.032|60.451|6,045.148|28.131|0|0|0|5.50e-19|138.097|6,211.376|374.70|
|Sinusoid_RTR|8/30|26.7%|6.141|125.440|12,543.971|203.353|0|0|3.70e-22|9.18e-21|52.577|12,799.901|878.23|
|BIAGT|1/1|100.0%|3.717|69.591|6,959.079|55.019|0|0|0|8.77e-21|1.168|7,015.266|436.14|
|BicchiTangents|1/1|100.0%|0.205|42.102|4,210.199|54.082|0|0|0|2.25e-19|2.038|4,266.319|226.05|
|BL_Dijkstra|1/1|100.0%|7.598|45.140|4,514.017|35.500|0|0|0|989,790.019|17.902|994,357.438|75,893.30|
|CPRM|30/30|100.0%|10.080|79.289|7,928.859|81.643|0|0|2.53e-25|1.46e-21|178.533|8,189.035|525.84|
|DPGrid|1/1|100.0%|2.649|25.131|2,513.098|21.972|0|0|92,101.985|0|249.195|94,886.250|7,151.64|
|GraphBellman|0/1|0.0%|23.417|—|—|—|—|—|—|—|—|—|—|
|HA_CG|1/1|100.0%|17.148|92.963|9,296.321|69.992|0|0|0|2.16e-10|3.428|9,369.740|616.08|
|HJBA|30/30|100.0%|0.984|48.947|4,894.739|44.900|0|0|0|3.68e-21|1.629|4,941.268|277.63|
|OSEHS|0/1|0.0%|97.039|—|—|—|—|—|—|—|—|—|—|
|RRTStarConnect|30/30|100.0%|0.112|68.269|6,826.911|82.290|0|0|0|8.44e-20|7.579|6,916.780|428.61|
|SmoothBiRRT|12/30|40.0%|75.445|55.435|5,543.516|67.261|0|0|0|3.27e-20|10.683|5,621.460|329.62|
|TEB|30/30|100.0%|49.689|64.802|6,480.225|50.337|0|0|0|1.53e-20|32.940|6,563.502|401.61|
|WGRRT|29/30|96.7%|3.754|62.498|6,249.823|73.879|0|0|0|3.28e-19|4.933|6,328.635|383.66|
|AnytimePSRO|1/1|100.0%|20.631|26.640|2,664.006|18.019|0|0|0|0|253.743|2,935.769|124.36|
|BOMP|1/1|100.0%|20.983|24.344|2,434.369|14.989|0|0.005|0|0|247.591|2,696.953|106.11|
|DFTPAV_Path|1/1|100.0%|25.036|38.757|3,875.748|36.490|0|0|2.53e-25|7.54e-21|6.573|3,918.811|199.49|
|DL_IAPS_PJSO|1/1|100.0%|16.609|47.032|4,703.155|24.469|0|0|5.92e-21|7.47e-21|2.939|4,730.562|261.53|
|Eta3|1/1|100.0%|86.435|17.267|1,726.716|32.520|0|0.008|2.53e-25|2.44e-17|1.898|1,761.142|34.59|
|H_OBCA|1/1|100.0%|24.187|18.003|1,800.268|22.104|0|0.015|0|1.62e-23|6.281|1,828.668|39.76|
|HyperplaneOCP|0/1|0.0%|107.093|—|—|—|—|—|—|—|—|—|—|
|IndirectOCP|1/1|100.0%|44.053|11.773|1,177.313|21.478|0|0|0|0|109.689|1,308.480|0|
|KinoDeform|29/30|96.7%|7.311|40.307|4,030.726|54.985|0|0|0|7.47e-24|2.748|4,088.459|212.46|
|LIOM|1/1|100.0%|102.149|100.000|9,999.999|315.920|0|0|0|2.12e-11|2,085.486|12,401.406|847.77|
|PointPotentialOCP|0/1|0.0%|115.877|—|—|—|—|—|—|—|—|—|—|
|RITP|1/1|100.0%|16.062|42.021|4,202.082|23.329|0|0|8.32e-22|2.66e-21|0.865|4,226.276|222.99|
|SE2_NMPC|0/1|0.0%|108.538|—|—|—|—|—|—|—|—|—|—|
|SLiFS|1/1|100.0%|28.807|67.602|6,760.213|70.862|0|0|0|1.53e-20|546.521|7,377.596|463.83|
|STC|0/1|0.0%|24.789|—|—|—|—|—|—|—|—|—|—|
|TDR_OBCA|1/1|100.0%|25.937|26.232|2,623.173|31.878|0|0.039|0|6.47e-23|411.379|3,066.469|134.35|
|TPCKC|0/1|0.0%|115.276|—|—|—|—|—|—|—|—|—|—|
|TriangleArea|1/1|100.0%|17.456|26.850|2,684.980|37.787|0|0|0|0|334.796|3,057.564|133.67|
|VPF|1/1|100.0%|19.367|22.646|2,264.569|32.264|0|0|0|0|62.763|2,359.596|80.33|
|GuidanceRules|1/1|100.0%|0.017|17.413|1,741.263|18.743|54.342|2.681|0|2.94e-21|17.974|1,835.003|40.24|
|FeedbackParking|0/1|0.0%|14.176|—|—|—|—|—|—|—|—|—|—|
|NeuralFieldParking|1/1|100.0%|6.301|53.514|5,351.433|54.699|0|0|0|2.10e-12|0.991|5,407.123|313.24|
|HOPE|24/30|80.0%|6.147|84.588|8,458.834|126.050|0|0|0|15,546.228|5.678|24,136.790|1,744.64|

[Case data](cases/Case10.mat) · [Plot data](figures/data/HA_CG_10_01.npz) · [Cost key](#the-seven-cost-terms) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-11)

### Case 11

**Tandem carport · rear position parking.** The target lies behind an occupied tandem space. Four roof-support columns constrain the approach along the sides of the carport.

![Case 11. HA_CG vehicle footprints and signed reference and tracked speeds.](figures/case-11.png)

**Lowest cost 1,049.330** · TPCKC, trial 1. No contact was detected in either check for this run.

|Planner|Solved|Success|Plan s|Execution s|100T|Smooth|Open|Closed|Start|Goal|Track|Cost|Loss %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BiRRT_HC|30/30|100.0%|0.033|44.303|4,430.343|76.381|0|0|0|4.94e-20|14.719|4,521.443|330.89|
|BiRRT_HCR|30/30|100.0%|0.095|59.412|5,941.151|76.750|0|0|0|8.80e-20|7.239|6,025.139|474.19|
|CC_PRM|30/30|100.0%|0.143|45.487|4,548.654|58.261|0|0|0|0.473|4.063|4,611.451|339.47|
|LamirauxSmooth|30/30|100.0%|0.946|123.251|12,325.117|236.423|0|0|1.97e-23|1.86e-21|17.459|12,578.999|1,098.77|
|LaumondRS|30/30|100.0%|0.732|38.737|3,873.702|34.221|0|0|0|8.66e-22|0.630|3,908.553|272.48|
|RTR_TTS|30/30|100.0%|0.059|22.201|2,220.133|28.893|0|0|0|2.39e-19|92.368|2,341.394|123.13|
|Sinusoid_RTR|30/30|100.0%|0.331|24.983|2,498.339|35.328|0|0|1.97e-22|3.16e-20|19.659|2,553.327|143.33|
|BIAGT|1/1|100.0%|0.161|39.689|3,968.926|51.333|0|0|0|1.28e-20|0.467|4,020.726|283.17|
|BicchiTangents|1/1|100.0%|0.220|24.695|2,469.525|29.664|0|0|0|7.28e-21|0.530|2,499.719|138.22|
|BL_Dijkstra|1/1|100.0%|19.079|42.360|4,235.988|33.744|0|0|0|728,889.394|0.379|733,159.505|69,769.32|
|CPRM|30/30|100.0%|9.525|44.583|4,458.294|46.468|0|0.014|1.97e-23|2.34e-21|262.067|4,766.843|354.27|
|DPGrid|1/1|100.0%|8.992|25.325|2,532.462|25.232|0|0|42,172.147|0|164.224|44,894.064|4,178.36|
|GraphBellman|0/1|0.0%|16.593|—|—|—|—|—|—|—|—|—|—|
|HA_CG|1/1|100.0%|1.249|39.076|3,907.643|34.212|0|0|0|1.21e-09|1.102|3,942.957|275.76|
|HJBA|30/30|100.0%|1.025|51.519|5,151.869|60.625|0|0|0|3.23e-20|4.503|5,216.998|397.17|
|OSEHS|1/1|100.0%|0.719|24.488|2,448.836|32.867|0|0|0|1.85e-21|0.554|2,482.257|136.56|
|RRTStarConnect|30/30|100.0%|0.085|47.921|4,792.129|61.406|0|0|0|9.65e-20|4.836|4,858.371|363.00|
|SmoothBiRRT|30/30|100.0%|7.753|46.687|4,668.665|56.327|0|0|0|3.37e-20|5.990|4,730.983|350.86|
|TEB|30/30|100.0%|11.856|29.526|2,952.612|28.224|0|0|0|1.44e-20|4.446|2,985.282|184.49|
|WGRRT|28/30|93.3%|6.081|55.057|5,505.687|69.458|0|0|0|3.91e-19|3.687|5,578.832|431.66|
|AnytimePSRO|1/1|100.0%|9.216|11.429|1,142.918|25.969|0|0|0|0|107.072|1,275.959|21.60|
|BOMP|1/1|100.0%|6.767|11.953|1,195.250|21.623|0|0|0|0|15.238|1,232.111|17.42|
|DFTPAV_Path|1/1|100.0%|7.697|19.238|1,923.804|22.087|0|0|1.97e-23|3.22e-21|1.120|1,947.011|85.55|
|DL_IAPS_PJSO|1/1|100.0%|2.379|52.086|5,208.597|21.727|0|0|5.83e-22|4.37e-20|0.628|5,230.952|398.50|
|Eta3|1/1|100.0%|63.049|12.078|1,207.801|21.004|0|0|1.36e-22|2.46e-19|1.774|1,230.579|17.27|
|H_OBCA|1/1|100.0%|9.128|11.110|1,111.004|16.215|0|0|0|6.47e-23|2.026|1,129.244|7.62|
|HyperplaneOCP|0/1|0.0%|91.664|—|—|—|—|—|—|—|—|—|—|
|IndirectOCP|0/1|0.0%|25.156|—|—|—|—|—|—|—|—|—|—|
|KinoDeform|25/30|83.3%|10.762|33.685|3,368.529|51.202|0|0|0|7.88e-25|1.821|3,421.551|226.07|
|LIOM|1/1|100.0%|90.063|60.313|6,031.258|141.868|0|0|0|8.04e-11|870.469|7,043.596|571.25|
|PointPotentialOCP|1/1|100.0%|27.249|27.671|2,767.095|14.030|0|0.015|0|6.16e-23|3.411|2,784.552|165.36|
|RITP|1/1|100.0%|0.916|37.224|3,722.353|19.511|0|0|1.23e-21|4.01e-21|0.380|3,742.244|256.63|
|SE2_NMPC|0/1|0.0%|94.950|—|—|—|—|—|—|—|—|—|—|
|SLiFS|1/1|100.0%|21.174|35.145|3,514.510|66.016|0|0|0|1.44e-20|170.750|3,751.276|257.49|
|STC|0/1|0.0%|12.597|—|—|—|—|—|—|—|—|—|—|
|TDR_OBCA|1/1|100.0%|11.608|23.331|2,333.109|28.604|0|0|0|0|648.567|3,010.280|186.88|
|TPCKC|1/1|100.0%|26.473|9.052|905.207|21.214|0|0|0|0|122.909|1,049.330|0|
|TriangleArea|1/1|100.0%|4.243|11.400|1,140.000|28.967|0|0|0|0|77.893|1,246.860|18.82|
|VPF|1/1|100.0%|3.562|16.227|1,622.681|23.745|0|0|0|0|23.689|1,670.115|59.16|
|GuidanceRules|0/1|0.0%|0.002|—|—|—|—|—|—|—|—|—|—|
|FeedbackParking|0/1|0.0%|4.493|—|—|—|—|—|—|—|—|—|—|
|NeuralFieldParking|1/1|100.0%|1.592|26.480|2,647.974|34.905|0|0|0|2.03e-06|0.618|2,683.497|155.73|
|HOPE|29/30|96.7%|2.404|253.088|25,308.826|508.290|0.007|1.15e-04|0|17,363.817|16.649|43,197.588|4,016.68|

[Case data](cases/Case11.mat) · [Plot data](figures/data/HA_CG_11_01.npz) · [Cost key](#the-seven-cost-terms) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-12)

### Case 12

**Offset doorway · wall-side garage parking.** A 3.6 m opening leads into a garage. Its centerline lies 3.0 m from the wall-side target centerline, requiring lateral repositioning inside.

![Case 12. HA_CG vehicle footprints and signed reference and tracked speeds.](figures/case-12.png)

**Lowest cost 1,205.322** · IndirectOCP, trial 1. No contact was detected in either check for this run.

|Planner|Solved|Success|Plan s|Execution s|100T|Smooth|Open|Closed|Start|Goal|Track|Cost|Loss %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BiRRT_HC|30/30|100.0%|0.035|32.181|3,218.098|52.515|0|0|0|1.93e-20|9.982|3,280.595|172.18|
|BiRRT_HCR|30/30|100.0%|0.120|43.635|4,363.483|56.282|0|0|0|2.36e-20|4.670|4,424.435|267.07|
|CC_PRM|30/30|100.0%|1.079|49.059|4,905.857|60.847|0|0|0|7.16e-20|4.007|4,970.711|312.40|
|LamirauxSmooth|30/30|100.0%|12.457|182.464|18,246.439|357.256|0|0|0|2.88e-21|19.920|18,623.615|1,445.12|
|LaumondRS|30/30|100.0%|12.143|36.734|3,673.427|35.620|0|0|0|1.78e-20|1.166|3,710.213|207.82|
|RTR_TTS|19/30|63.3%|8.927|795.977|79,597.748|700.741|0|0|0|7.65e-18|961.979|81,260.468|6,641.80|
|Sinusoid_RTR|3/30|10.0%|5.566|206.750|20,675.010|472.245|0|0|1.32e-22|4.11e-23|158.553|21,305.808|1,667.64|
|BIAGT|1/1|100.0%|3.208|51.616|5,161.649|54.092|0|0|0|4.99e-21|1.175|5,216.916|332.82|
|BicchiTangents|1/1|100.0%|0.212|30.223|3,022.304|31.774|0|0|0|4.27e-20|0.489|3,054.568|153.42|
|BL_Dijkstra|1/1|100.0%|29.621|45.177|4,517.706|44.113|0|0|0|3,061,527.125|1.215|3,066,090.158|254,279.28|
|CPRM|28/30|93.3%|7.117|70.756|7,075.567|76.433|0|0|0|2.52e-21|112.659|7,264.659|502.72|
|DPGrid|1/1|100.0%|11.328|24.794|2,479.375|26.205|0|0|32,311.312|0|69.911|34,886.803|2,794.40|
|GraphBellman|0/1|0.0%|19.430|—|—|—|—|—|—|—|—|—|—|
|HA_CG|1/1|100.0%|12.873|69.600|6,959.995|54.256|0|0|0|9.59e-09|1.794|7,016.046|482.09|
|HJBA|30/30|100.0%|0.321|41.479|4,147.893|41.749|0|0|0|4.86e-21|1.826|4,191.467|247.75|
|OSEHS|1/1|100.0%|15.006|32.137|3,213.667|33.448|0|0|0|1.11e-20|1.295|3,248.410|169.51|
|RRTStarConnect|30/30|100.0%|0.221|41.810|4,181.012|49.781|0|0|0|1.48e-16|3.681|4,234.474|251.31|
|SmoothBiRRT|15/30|50.0%|71.390|44.500|4,449.975|51.814|0|0|0|6.12e-19|4.751|4,506.541|273.89|
|TEB|30/30|100.0%|24.741|59.183|5,918.277|42.978|0|0|0|2.39e-20|48.450|6,009.706|398.60|
|WGRRT|30/30|100.0%|4.167|51.916|5,191.616|63.164|0|0|0|1.05e-18|2.090|5,256.871|336.14|
|AnytimePSRO|1/1|100.0%|25.278|21.635|2,163.502|22.547|0|0|0|0|280.931|2,466.980|104.67|
|BOMP|1/1|100.0%|27.196|17.998|1,799.785|13.137|0|0|0|0|57.497|1,870.419|55.18|
|DFTPAV_Path|1/1|100.0%|45.254|23.923|2,392.320|29.190|0|0|0|2.05e-20|2.532|2,424.042|101.11|
|DL_IAPS_PJSO|1/1|100.0%|40.229|45.446|4,544.641|20.834|0|0|5.17e-21|4.58e-20|2.900|4,568.375|279.02|
|Eta3|1/1|100.0%|70.521|18.344|1,834.446|26.034|0|0.008|2.53e-25|1.96e-21|4.967|1,865.455|54.77|
|H_OBCA|1/1|100.0%|36.081|17.472|1,747.240|12.200|0|0.015|0|6.47e-23|6.248|1,765.703|46.49|
|HyperplaneOCP|0/1|0.0%|103.286|—|—|—|—|—|—|—|—|—|—|
|IndirectOCP|1/1|100.0%|34.301|11.637|1,163.672|22.143|0|0|0|0|19.508|1,205.322|0|
|KinoDeform|27/30|90.0%|10.101|39.798|3,979.810|61.674|0|0|0|0|2.179|4,043.663|235.48|
|LIOM|1/1|100.0%|69.700|61.712|6,171.210|203.925|0|0|0|2.52e-10|520.514|6,895.650|472.10|
|PointPotentialOCP|0/1|0.0%|105.314|—|—|—|—|—|—|—|—|—|—|
|RITP|1/1|100.0%|12.359|54.857|5,485.706|25.188|0|0|2.28e-22|2.02e-20|0.375|5,511.270|357.24|
|SE2_NMPC|0/1|0.0%|107.573|—|—|—|—|—|—|—|—|—|—|
|SLiFS|1/1|100.0%|24.114|63.541|6,354.058|82.783|0|0|0|2.39e-20|634.374|7,071.215|486.67|
|STC|0/1|0.0%|33.272|—|—|—|—|—|—|—|—|—|—|
|TDR_OBCA|1/1|100.0%|96.210|20.444|2,044.385|29.649|0|0|0|1.62e-23|274.129|2,348.163|94.82|
|TPCKC|0/1|0.0%|109.762|—|—|—|—|—|—|—|—|—|—|
|TriangleArea|1/1|100.0%|14.506|22.301|2,230.096|40.986|0|0|0|0|229.851|2,500.933|107.49|
|VPF|1/1|100.0%|18.797|16.367|1,636.704|19.209|0|0|0|0|15.206|1,671.120|38.65|
|GuidanceRules|0/1|0.0%|0.002|—|—|—|—|—|—|—|—|—|—|
|FeedbackParking|0/1|0.0%|9.177|—|—|—|—|—|—|—|—|—|—|
|NeuralFieldParking|1/1|100.0%|4.558|42.793|4,279.310|49.112|0|0|0|6.77e-13|1.907|4,330.329|259.27|
|HOPE|30/30|100.0%|2.188|403.449|40,344.942|721.418|0|0|0|1.97e-05|26.033|41,092.393|3,309.25|

[Case data](cases/Case12.mat) · [Plot data](figures/data/HA_CG_12_01.npz) · [Cost key](#the-seven-cost-terms) · [Overall results](#overall-results) · [All scenes](#parking-scenes)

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

### Data behind the figures and tables

[Trial records](results/trials400.json) retain the original planner timings, inputs to the cost function and counts for both contact checks. [Method records](results/methods.json) supply the categories, citations and review membership. [Goal visits](results/goal_visits.json) contain the full-trace goal checks for valid runs. The tables rescore archived plans using the recorded NMPC commands and a terminal hold wherever required. The workbook and the README share the same results.

Run `python results/build_readme.py` to regenerate this page. With Matplotlib installed, `python figures/draw_cases.py` regenerates the twelve current case plots. The [plot files](figures/data) contain the original path (x, y, heading), the 400 optimization poses and timestamps, and 1,501 display samples (time, reference speed, tracked speed, tracked x and y). Collision counts use the original scoring grids. Run python figures/draw_overview.py to draw the survey overview from those same paths.
