# CommonParking

**43 planners · 12 parking tasks · 5,736 timed attempts**

[Scenes](#parking-scenes) · [Overall results](#overall-results) · [Methods and publications](#methods-and-publications) · [Scoring](#how-scoring-works) · [Case tables](#results-by-case) · [Run and verify](#run-and-verify) · [Download Excel](results/CommonParking.xlsx?raw=true)

CommonParking measures how often a planner returns a valid parking maneuver within 100 seconds. A shared tracking simulation then measures maneuver duration, smoothness and obstacle contact on twelve static maps using the same vehicle.

## Parking scenes

![The twelve parking scenes in survey Figure 9, with gray obstacles, a green starting vehicle, a red goal and blue planned footprints.](figures/survey-fig9.png)

**Survey Fig. 9.** Read left to right, then top to bottom. Gray polygons are obstacles. Green and red arrows show the initial and target headings. The blue line traces the rear-axle midpoint. Translucent rectangles show the physical vehicle about every 0.8 m along an open-loop path produced by hybrid A\* search and conjugate-gradient smoothing (HA_CG).

This overview reproduces the survey illustration. The [case tables](#results-by-case) show the **current HA_CG runs** on the same twelve maps and poses. The paths differ because the planner settings changed. Each new plot pairs the planned footprints with the reference and tracked speeds.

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
| Plan s | Mean elapsed planning time in seconds across **all** attempts, including unsuccessful calls and overruns. This is wall-clock time on the test host. Summed CPU time across threads was not recorded. |
| Loss % | For each valid attempt, compute **100 × (J / J<sub>best</sub> − 1)**. J<sub>best</sub> is the lowest valid cost observed in the same case across all planners and trials. Average within each case, then give equal weight to each case with a valid result. Lower is better. |
| Cases | Number of cases that contribute to mean loss. A zero loss counts. A case with no valid output contributes to the failure rate and stays out of the loss mean. |

**5,304 of 5,736 attempts returned valid plans.** These counts describe planning success. Contact is penalized separately. In [case 02](#case-02) and [case 09](#case-09) the lowest penalized cost includes contact. Both tables also identify the lowest cost with zero detected contact in both checks.

|Planner|Family|Survey|Solved|Success|Plan s|Loss %|Cases|
|---|---|:---:|---:|---:|---:|---:|---:|
|[BiRRT_HC](planners/BiRRT_HC)|Geometric|○|360/360|100.0%|0.496|197.27|12/12|
|[BiRRT_HCR](planners/BiRRT_HCR)|Geometric|×|340/360|94.4%|6.910|307.35|12/12|
|[CC_PRM](planners/CC_PRM)|Geometric|○|360/360|100.0%|1.522|268.88|12/12|
|[LamirauxSmooth](planners/LamirauxSmooth)|Geometric|○|360/360|100.0%|1.420|1,053.21|12/12|
|[LaumondRS](planners/LaumondRS)|Geometric|○|360/360|100.0%|0.013|203.35|12/12|
|[RTR_TTS](planners/RTR_TTS)|Geometric|×|326/360|90.6%|1.978|1,250.97|12/12|
|[Sinusoid_RTR](planners/Sinusoid_RTR)|Geometric|○|199/360|55.3%|3.098|764.18|12/12|
|[BIAGT](planners/BIAGT)|Sampling and search|×|11/12|91.7%|10.089|314.75|11/12|
|[BicchiTangents](planners/BicchiTangents)|Sampling and search|×|10/12|83.3%|0.191|123.73|10/12|
|[BL_Dijkstra](planners/BL_Dijkstra)|Sampling and search|○|11/12|91.7%|19.822|128,181.07|11/12|
|[CPRM](planners/CPRM)|Sampling and search|○|347/360|96.4%|12.575|353.92|12/12|
|[DPGrid](planners/DPGrid)|Sampling and search|×|11/12|91.7%|12.016|3,753.16|11/12|
|[GraphBellman](planners/GraphBellman)|Sampling and search|×|1/12|8.3%|24.121|204,362.98|1/12|
|[HA_CG](planners/HA_CG)|Sampling and search|○|12/12|100.0%|0.673|371.48|12/12|
|[HJBA](planners/HJBA)|Sampling and search|○|360/360|100.0%|0.655|214.42|12/12|
|[OSEHS](planners/OSEHS)|Sampling and search|○|9/12|75.0%|30.419|133.23|9/12|
|[RRTStarConnect](planners/RRTStarConnect)|Sampling and search|○|360/360|100.0%|0.359|236.95|12/12|
|[SmoothBiRRT](planners/SmoothBiRRT)|Sampling and search|×|265/360|73.6%|40.286|315.50|11/12|
|[TEB](planners/TEB)|Sampling and search|○|360/360|100.0%|19.226|232.48|12/12|
|[WGRRT](planners/WGRRT)|Sampling and search|○|354/360|98.3%|2.447|360.30|12/12|
|[AnytimePSRO](planners/AnytimePSRO)|Numerical optimization|×|12/12|100.0%|8.344|59.84|12/12|
|[BOMP](planners/BOMP)|Numerical optimization|○|12/12|100.0%|8.043|57.23|12/12|
|[DFTPAV_Path](planners/DFTPAV_Path)|Numerical optimization|○|12/12|100.0%|12.937|119.46|12/12|
|[DL_IAPS_PJSO](planners/DL_IAPS_PJSO)|Numerical optimization|○|12/12|100.0%|20.568|275.71|12/12|
|[Eta3](planners/Eta3)|Numerical optimization|×|9/12|75.0%|57.909|34.25|9/12|
|[H_OBCA](planners/H_OBCA)|Numerical optimization|○|12/12|100.0%|13.423|21.60|12/12|
|[HyperplaneOCP](planners/HyperplaneOCP)|Numerical optimization|×|8/12|66.7%|54.235|0.66|8/12|
|[IndirectOCP](planners/IndirectOCP)|Numerical optimization|○|7/12|58.3%|24.739|1,201.63|7/12|
|[KinoDeform](planners/KinoDeform)|Numerical optimization|×|332/360|92.2%|7.546|195.63|12/12|
|[LIOM](planners/LIOM)|Numerical optimization|○|12/12|100.0%|40.173|344.04|12/12|
|[PointPotentialOCP](planners/PointPotentialOCP)|Numerical optimization|○|6/12|50.0%|58.709|61.54|6/12|
|[RITP](planners/RITP)|Numerical optimization|○|12/12|100.0%|1.302|244.09|12/12|
|[SE2_NMPC](planners/SE2_NMPC)|Numerical optimization|○|5/12|41.7%|67.383|4.75|5/12|
|[SLiFS](planners/SLiFS)|Numerical optimization|×|12/12|100.0%|13.322|294.37|12/12|
|[STC](planners/STC)|Numerical optimization|×|8/12|66.7%|9.672|145.83|8/12|
|[TDR_OBCA](planners/TDR_OBCA)|Numerical optimization|○|11/12|91.7%|37.011|100.35|11/12|
|[TPCKC](planners/TPCKC)|Numerical optimization|○|8/12|66.7%|52.473|66.46|8/12|
|[TriangleArea](planners/TriangleArea)|Numerical optimization|○|12/12|100.0%|3.519|64.00|12/12|
|[VPF](planners/VPF)|Numerical optimization|○|12/12|100.0%|6.986|55.26|12/12|
|[GuidanceRules](planners/GuidanceRules)|Knowledge-based|○|7/12|58.3%|0.030|36.78|7/12|
|[FeedbackParking](planners/FeedbackParking)|Simulation-based|○|4/12|33.3%|5.923|493.46|4/12|
|[NeuralFieldParking](planners/NeuralFieldParking)|Simulation-based|○|12/12|100.0%|6.718|230.68|12/12|
|[HOPE](planners/HOPE)|Learning-based|○|351/360|97.5%|1.542|1,982.65|12/12|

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

## How scoring works

### What counts as a solution

1. **Return a plan within 100 s.** The planner must report a complete result that meets the applicable solver termination or progress criterion. A candidate left in memory after a failed solve cannot qualify on that basis alone. The [output adapter](scoring/ExportSceneReferences.m) reads the underlying solver flag when a wrapper combines convergence with a separate quality test. The trial record preserves both decisions.
2. **Connect the prescribed poses.** At both open-loop endpoints the absolute error must be at most 5 cm in each coordinate and at most 1° in wrapped heading. The initial and final speeds must be within 0.01 m/s of rest. The [validity checks](scoring/local_tracking.py) reject malformed samples, disconnected segments, impossible travel times and violations of the physical bounds.
3. **Score each valid plan.** Contact and imperfect closed-loop tracking add cost. They do not change the planning flag. A failed trial receives no cost or loss. Its measured planning time still counts.

The vehicle has a 2.8 m wheelbase, 0.96 m front overhang, 0.929 m rear overhang and 1.942 m width. Speed is bounded by 2.5 m/s in either direction, acceleration by 1 m/s², steering angle by 0.7 rad and steering rate by 0.5 rad/s. Planners receive a 1 cm allowance on each side. Both collision tests use the uninflated physical rectangle.

### Which configurations are checked

| Stage | Samples and interpretation |
|---|---|
| Open loop · p | For a numerical optimizer, test the 400 collision configurations on its equally spaced time mesh, including both endpoints. For every other output, test the original discrete path or trajectory poses. Divide the number of poses in contact by the number checked. Extra interpolation points do not enter this count. |
| Time assignment | A timed trajectory keeps its clock. A geometric path receives a bounded speed profile, with stops for reversals and steering changes where required. The resulting duration **T** also sets the closed-loop simulation horizon. The evaluation clock for a path can differ from its optimization mesh clock. |
| Closed loop · q | A common nonlinear model predictive controller tracks the reference at 0.1 s intervals with a 20-step horizon. A bounded bicycle model advances at steps of at most 1 ms. Divide the number of executed frames in contact by all integrated frames, including the first and last. |
| Contact | The [separating-axis test](scoring/scene_geometry.py) checks each vehicle rectangle against the obstacle polygons. Touching counts as contact. A sample touching two obstacles counts once. Both p and q lie between zero and one. |

An obstacle crossing between two clear optimization nodes adds no open-loop point penalty. If the simulated vehicle contacts an obstacle there, the closed-loop frames contribute to q. A tracker that steers clear of an open-loop contact still leaves the penalty for p in the score.

### The seven cost terms

**J = 100T + Smooth + Open + Closed + Start + Goal + Track**. The components use seconds, metres and radians, with heading errors normalized by 1°. Planning latency appears only in the timing column.

| Column | Contribution to J | Measurement |
|---|---|---|
| 100T | 100 × T | Maneuver duration from the timed reference, in seconds. |
| Smooth | 1 × ∫(a² + v²ω²) dt + 1 × ∫φ² dt + 5 × N | All terms use **closed-loop** motion. The symbols denote acceleration a, speed v, steering rate ω and steering angle φ. N counts sign changes after excluding speeds below 0.01 m/s in magnitude. |
| Open | **100 × p** | Fraction of submitted configurations in contact. |
| Closed | **10 × q** | Fraction of executed frames in contact. |
| Start | 100,000 × [(Δx / 0.01)² + (Δy / 0.01)² + (Δθ / 1°)²] | Open-loop initial pose error. |
| Goal | Same formula at the target | Open-loop final pose error. |
| Track | 10,000 × (A + G) × (1 + 10,000 r²) | Discrepancy between planned and executed motion over the full horizon. |

**Tracking.** A sums the absolute triangle areas between corresponding path segments, so deviations on opposite sides cannot cancel. G is the time mean of squared position error plus (2.8 × wrapped heading error in radians)². Project the final executed pose onto the reference using that same pose distance. The last closest sample gives r, the fraction of planned distance still remaining. An early stop can therefore increase the tracking cost even on a straight path.

**Example.** In case 02, GuidanceRules touched obstacles at 28 of 242 submitted poses and 3,353 of 16,134 executed frames. The two contributions are 11.570 and 2.078. Both grow linearly from zero. Even full contact in both checks adds at most 110 points, equivalent to 1.1 s of maneuver duration. This tradeoff makes the contact columns essential when interpreting a low cost.

### Did the tracked vehicle reach the goal region?

The [goal check](scoring/goal_visit.py) inspects every executed frame, including frames before the last one. It records entry into the ±5 cm box around the target and separately checks whether the heading was also within 1° **in that same frame**. It records the first such time and the final errors. Entering the box alone does not establish a stationary finish.

| Closed-loop diagnostic | Valid plans meeting it |
|---|---:|
| Entered the position box at least once | 5,304 / 5,304 |
| Met position and heading together at least once | 5,299 / 5,304 |
| Met position and heading together in the final frame | 5,299 / 5,304 |

The five exceptions to the combined test were CPRM (case 01, trials 15 and 21, and case 04, trial 17), IndirectOCP (case 07, trial 1) and TPCKC (case 08, trial 1). The [per-trial diagnostics](results/goal_visits.json) accompany the continuous tracking penalty. The success denominator stays tied to open-loop planning.

### Timing and repeatability

The online budget is 100 s per attempt. For methods that refine an incumbent, the target refinement cutoff is the earlier of 100 s and twice the first-solution time. Returning a result can take additional time. A call returning after 100 s counts as unsuccessful, and its actual elapsed time is retained. Offline preparation, worker-pool startup, policy loading, tracking and scoring are outside the planning clock. HJBA uses up to eight workers. HOPE runs inference on the CPU.

The seed is `261210000 + 100 × case_id + trial`, with indices starting at one. Some repeats coincide when a random refinement stage is never reached. Each implementation uses the same [settings](protocol/selected_settings.json) across all cases. These settings were adapted on the twelve cases. The figures and scores describe this benchmark and the recorded implementations.

[Scoring code](scoring/local_tracking.py) · [Tracker weights](scoring/tracker_settings.json) · [Reference construction](evaluation/+cpe/MakeReference.m) · [Aggregation code](scoring/aggregate.py) · [Protocol details](scoring/README.md)

## Results by case

Each table covers all 43 planners. **Solved** counts valid runs. **Plan s** averages elapsed planning seconds across every run. **T s** is maneuver duration. The seven cost columns, **Cost** and **Loss %** average valid runs only. A dash means no valid result. A reported zero is measured. A small nonzero number may use scientific notation.

Each reference below is an individual trial. A stochastic method can supply the lowest-cost trial while its average loss remains positive. The comparison uses full precision before rounding. The [workbook](results/CommonParking.xlsx?raw=true) includes the individual trials below each case table.

The footprints and signed speeds use **HA_CG, trial 1** throughout. The path length follows the submitted rear-axle polyline. The blue profile is the timed reference and the dashed orange profile is the simulated response.

[01](#case-01) · [02](#case-02) · [03](#case-03) · [04](#case-04) · [05](#case-05) · [06](#case-06) · [07](#case-07) · [08](#case-08) · [09](#case-09) · [10](#case-10) · [11](#case-11) · [12](#case-12)

### Case 01

**Parallel · open slot.** Two parked cars and a curb define a nominal 7.0 m parallel slot. The vehicle starts oblique to the curb.

![Case 01. HA_CG vehicle footprints and signed reference and tracked speeds.](figures/case-01.png)

**Lowest cost 1,091.988** · SE2_NMPC, trial 1. No contact was detected in either check for this run.

|Planner|Solved|Success|Plan s|T s|100T|Smooth|Open|Closed|Start|Goal|Track|Cost|Loss %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BiRRT_HC|30/30|100.0%|0.064|32.387|3,238.718|53.902|0|0|0|2.21e-20|11.669|3,304.290|202.59|
|BiRRT_HCR|30/30|100.0%|0.137|36.747|3,674.690|48.790|0|0|0|2.12e-20|4.586|3,728.066|241.40|
|CC_PRM|30/30|100.0%|0.229|39.893|3,989.307|49.477|0|0|0|4.60e-20|2.851|4,041.635|270.12|
|LamirauxSmooth|30/30|100.0%|0.542|198.774|19,877.360|377.999|0|0|0|1.83e-21|30.485|20,285.844|1,757.70|
|LaumondRS|30/30|100.0%|0.015|41.532|4,153.194|38.196|0|0|0|1.78e-20|0.968|4,192.358|283.92|
|RTR_TTS|26/30|86.7%|2.697|133.210|13,320.988|145.663|0|0|0|3.18e-19|2,927.550|16,394.201|1,401.32|
|Sinusoid_RTR|19/30|63.3%|2.863|99.282|9,928.176|201.377|0|0|6.54e-23|1.08e-22|56.387|10,185.940|832.79|
|BIAGT|1/1|100.0%|2.305|32.617|3,261.740|39.817|0|0|0|1.28e-21|1.382|3,302.939|202.47|
|BicchiTangents|0/1|0.0%|0.193|—|—|—|—|—|—|—|—|—|—|
|BL_Dijkstra|1/1|100.0%|33.136|87.410|8,741.043|69.903|0|0|0|1,301,474.470|6.908|1,310,292.325|119,891.43|
|CPRM|30/30|100.0%|17.764|37.355|3,735.547|42.008|0|0|0|2.04e-21|498.000|4,275.555|291.54|
|DPGrid|1/1|100.0%|12.271|19.273|1,927.260|25.771|0|0|51,930.954|2.47e-22|98.411|53,982.395|4,843.50|
|GraphBellman|0/1|0.0%|23.522|—|—|—|—|—|—|—|—|—|—|
|HA_CG|1/1|100.0%|0.889|42.663|4,266.341|38.875|0|0|0|3.03e-09|2.004|4,307.220|294.44|
|HJBA|30/30|100.0%|0.352|29.834|2,983.430|36.214|0|0|0|5.07e-21|1.718|3,021.361|176.68|
|OSEHS|1/1|100.0%|17.521|25.709|2,570.943|31.108|0|0|0|1.43e-21|1.388|2,603.439|138.41|
|RRTStarConnect|30/30|100.0%|0.048|30.845|3,084.505|40.545|0|0|0|5.38e-21|2.153|3,127.203|186.38|
|SmoothBiRRT|29/30|96.7%|14.262|42.126|4,212.612|58.510|0|0|0|1.34e-20|8.016|4,279.139|291.87|
|TEB|30/30|100.0%|13.536|30.539|3,053.893|32.533|0|0|0|1.09e-20|8.898|3,095.325|183.46|
|WGRRT|30/30|100.0%|0.247|54.465|5,446.530|72.113|0|0|0|4.18e-21|2.344|5,520.987|405.59|
|AnytimePSRO|1/1|100.0%|14.143|13.453|1,345.263|20.504|0|0|0|0|148.797|1,514.564|38.70|
|BOMP|1/1|100.0%|5.868|15.971|1,597.068|17.536|0|0.013|0|0|27.628|1,642.246|50.39|
|DFTPAV_Path|1/1|100.0%|17.770|27.963|2,796.320|27.514|0|0|0|5.69e-21|1.824|2,825.658|158.76|
|DL_IAPS_PJSO|1/1|100.0%|7.940|43.178|4,317.809|21.249|0|0|1.41e-20|1.47e-20|1.637|4,340.695|297.50|
|Eta3|1/1|100.0%|66.880|17.214|1,721.400|24.352|0|0|1.01e-24|9.99e-21|2.029|1,747.781|60.05|
|H_OBCA|1/1|100.0%|17.097|12.850|1,285.005|19.058|0|0.012|0|1.62e-23|1.494|1,305.569|19.56|
|HyperplaneOCP|1/1|100.0%|84.852|10.661|1,066.083|24.497|0|0|0|1.62e-23|7.604|1,098.184|0.57|
|IndirectOCP|1/1|100.0%|27.830|10.972|1,097.211|25.742|0|0|0|0|113.673|1,236.626|13.25|
|KinoDeform|29/30|96.7%|3.979|32.360|3,235.979|57.837|0|0|0|0|1.776|3,295.592|201.80|
|LIOM|1/1|100.0%|6.716|30.364|3,036.381|36.829|0|0|0|6.64e-09|143.178|3,216.387|194.54|
|PointPotentialOCP|1/1|100.0%|33.574|29.786|2,978.553|17.430|0|0.022|0|2.47e-22|2.036|2,998.040|174.55|
|RITP|1/1|100.0%|11.848|46.584|4,658.443|23.238|0|0|1.05e-21|5.13e-21|0.241|4,681.921|328.75|
|SE2_NMPC|1/1|100.0%|36.968|10.557|1,055.675|26.353|0|0|0|0|9.961|1,091.988|0|
|SLiFS|1/1|100.0%|7.695|36.517|3,651.687|26.055|0|0|0|1.09e-20|156.812|3,834.553|251.15|
|STC|1/1|100.0%|12.421|16.846|1,684.634|19.349|0|0|0|1.62e-23|127.459|1,831.443|67.72|
|TDR_OBCA|1/1|100.0%|46.125|17.363|1,736.292|27.587|0|0|0|1.22e-22|550.325|2,314.204|111.93|
|TPCKC|1/1|100.0%|42.187|10.597|1,059.729|26.084|0|0.007|0|0|373.456|1,459.274|33.63|
|TriangleArea|1/1|100.0%|2.033|13.470|1,347.020|27.934|0|0|0|0|115.589|1,490.544|36.50|
|VPF|1/1|100.0%|7.081|13.463|1,346.331|20.900|0|0|0|0|6.890|1,374.120|25.84|
|GuidanceRules|1/1|100.0%|0.221|16.076|1,607.638|20.791|2.479|1.476|0|9.87e-22|1.875|1,634.260|49.66|
|FeedbackParking|1/1|100.0%|4.201|42.548|4,254.792|52.886|0|0|2.06e-22|4.05e-24|375.400|4,683.077|328.86|
|NeuralFieldParking|1/1|100.0%|8.092|25.665|2,566.464|31.085|0|0|0|2.10e-07|0.996|2,598.544|137.96|
|HOPE|30/30|100.0%|0.175|35.643|3,564.258|49.508|0|0|0|9,272.160|1.223|12,887.149|1,080.15|

[Case data](cases/Case01.mat) · [Plot data](figures/data/HA_CG_01_01.npz) · [Cost key](#the-seven-cost-terms) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-02)

### Case 02

**Parallel · compact slot.** The start and goal match the first task. Shortening the nominal slot to 5.9 m reduces the space available for swinging the front end.

![Case 02. HA_CG vehicle footprints and signed reference and tracked speeds.](figures/case-02.png)

**Lowest cost 1,643.953** · GuidanceRules, trial 1. This run had contact at 28/242 submitted poses and 3,353/16,134 executed frames. **Lowest cost with no detected contact 1,713.051** · HyperplaneOCP, trial 1.

|Planner|Solved|Success|Plan s|T s|100T|Smooth|Open|Closed|Start|Goal|Track|Cost|Loss %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BiRRT_HC|30/30|100.0%|5.632|47.550|4,754.972|85.368|0|1.49e-05|0|3.16e-20|10.727|4,851.067|195.09|
|BiRRT_HCR|10/30|33.3%|81.756|63.565|6,356.477|96.561|0|0|0|2.65e-20|7.139|6,460.177|292.97|
|CC_PRM|30/30|100.0%|15.257|91.798|9,179.808|171.099|0|0|0|20.703|4.446|9,376.057|470.34|
|LamirauxSmooth|30/30|100.0%|0.754|306.841|30,684.064|622.398|0|0|0|1.24e-21|42.871|31,349.333|1,806.95|
|LaumondRS|30/30|100.0%|0.013|35.960|3,595.953|41.852|0|0|0|6.26e-23|1.209|3,639.013|121.36|
|RTR_TTS|24/30|80.0%|2.918|324.447|32,444.720|247.112|0|0.001|0|1.35e-18|4,248.092|36,939.926|2,147.02|
|Sinusoid_RTR|13/30|43.3%|4.442|166.655|16,665.491|503.153|0|0|1.08e-22|4.00e-22|239.858|17,408.502|958.94|
|BIAGT|1/1|100.0%|1.487|56.908|5,690.789|76.361|0|0|0|6.02e-21|1.530|5,768.680|250.90|
|BicchiTangents|0/1|0.0%|0.159|—|—|—|—|—|—|—|—|—|—|
|BL_Dijkstra|0/1|0.0%|33.815|—|—|—|—|—|—|—|—|—|—|
|CPRM|22/30|73.3%|17.321|55.247|5,524.733|59.302|0|0|0|1.84e-21|187.357|5,771.392|251.07|
|DPGrid|0/1|0.0%|0.476|—|—|—|—|—|—|—|—|—|—|
|GraphBellman|0/1|0.0%|23.111|—|—|—|—|—|—|—|—|—|—|
|HA_CG|1/1|100.0%|0.218|59.012|5,901.200|64.307|0|0|0|2.35e-08|3.752|5,969.259|263.10|
|HJBA|30/30|100.0%|0.308|37.503|3,750.252|44.490|0|0|0|3.20e-21|1.826|3,796.567|130.94|
|OSEHS|1/1|100.0%|18.644|35.546|3,554.557|36.257|0|0|0|9.96e-23|1.189|3,592.002|118.50|
|RRTStarConnect|30/30|100.0%|3.547|38.762|3,876.249|48.972|0|0|0|4.56e-21|2.084|3,927.305|138.89|
|SmoothBiRRT|0/30|0.0%|97.038|—|—|—|—|—|—|—|—|—|—|
|TEB|30/30|100.0%|13.025|36.635|3,663.542|41.234|0|0|0|3.00e-21|14.836|3,719.612|126.26|
|WGRRT|27/30|90.0%|1.906|51.326|5,132.639|69.124|0|0|0|8.45e-20|2.062|5,203.825|216.54|
|AnytimePSRO|1/1|100.0%|8.300|17.811|1,781.053|24.593|0|0|0|0|166.424|1,972.070|19.96|
|BOMP|1/1|100.0%|11.091|20.427|2,042.731|23.545|0|0.017|0|0|237.862|2,304.154|40.16|
|DFTPAV_Path|1/1|100.0%|5.426|23.441|2,344.084|32.907|0|0|0|8.02e-22|1.492|2,378.483|44.68|
|DL_IAPS_PJSO|1/1|100.0%|14.727|51.525|5,152.472|28.083|0|0|9.10e-22|2.97e-20|2.606|5,183.161|215.29|
|Eta3|0/1|0.0%|96.948|—|—|—|—|—|—|—|—|—|—|
|H_OBCA|1/1|100.0%|9.315|17.870|1,787.025|17.138|0|0.016|0|2.53e-23|2.107|1,806.287|9.87|
|HyperplaneOCP|1/1|100.0%|58.636|16.865|1,686.492|23.793|0|0|0|1.01e-24|2.766|1,713.051|4.20|
|IndirectOCP|0/1|0.0%|33.265|—|—|—|—|—|—|—|—|—|—|
|KinoDeform|15/30|50.0%|34.387|38.766|3,876.607|78.328|0|0|0|0|1.835|3,956.769|140.69|
|LIOM|1/1|100.0%|43.010|29.094|2,909.367|38.691|0|0|0|1.05e-06|222.841|3,170.899|92.88|
|PointPotentialOCP|1/1|100.0%|11.018|19.416|1,941.611|30.098|0|0.019|0|2.47e-22|1.843|1,973.571|20.05|
|RITP|1/1|100.0%|1.043|45.557|4,555.678|28.198|0|0|2.37e-21|2.19e-21|0.451|4,584.326|178.86|
|SE2_NMPC|0/1|0.0%|91.775|—|—|—|—|—|—|—|—|—|—|
|SLiFS|1/1|100.0%|17.152|42.524|4,252.389|53.348|0|0|0|3.00e-21|229.348|4,535.085|175.86|
|STC|1/1|100.0%|5.581|24.928|2,492.808|32.128|0|0|0|2.53e-23|189.446|2,714.382|65.11|
|TDR_OBCA|1/1|100.0%|42.117|22.169|2,216.906|28.067|0|0.623|0|6.26e-18|359.419|2,605.014|58.46|
|TPCKC|0/1|0.0%|99.900|—|—|—|—|—|—|—|—|—|—|
|TriangleArea|1/1|100.0%|2.554|18.069|1,806.870|30.384|0|0|0|0|202.717|2,039.971|24.09|
|VPF|1/1|100.0%|18.192|20.762|2,076.166|27.875|0|0|0|0|20.706|2,124.747|29.25|
|GuidanceRules|1/1|100.0%|0.023|16.076|1,607.638|20.791|11.570|2.078|0|9.87e-22|1.875|1,643.953|0|
|FeedbackParking|1/1|100.0%|3.774|42.975|4,297.497|52.111|0|0|2.06e-22|4.05e-24|338.185|4,687.792|185.15|
|NeuralFieldParking|1/1|100.0%|20.509|55.379|5,537.900|92.293|0|0|0|2.88e-08|1.241|5,631.433|242.55|
|HOPE|30/30|100.0%|0.384|77.047|7,704.716|152.050|0|0|0|43,564.423|1.977|51,423.166|3,028.02|

[Case data](cases/Case02.mat) · [Plot data](figures/data/HA_CG_02_01.npz) · [Cost key](#the-seven-cost-terms) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-03)

### Case 03

**Perpendicular · skewed neighbors.** The two neighboring vehicles are skewed relative to the bay. The rear wall limits how far the vehicle can back in while straightening.

![Case 03. HA_CG vehicle footprints and signed reference and tracked speeds.](figures/case-03.png)

**Lowest cost 1,008.356** · HyperplaneOCP, trial 1. No contact was detected in either check for this run.

|Planner|Solved|Success|Plan s|T s|100T|Smooth|Open|Closed|Start|Goal|Track|Cost|Loss %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BiRRT_HC|30/30|100.0%|0.015|28.062|2,806.229|47.715|0|0|0|1.90e-20|10.364|2,864.308|184.06|
|BiRRT_HCR|30/30|100.0%|0.051|33.928|3,392.761|44.344|0|0|0|2.65e-20|3.496|3,440.600|241.21|
|CC_PRM|30/30|100.0%|0.068|27.897|2,789.711|32.743|0|0|0|3.25e-20|2.398|2,824.852|180.14|
|LamirauxSmooth|30/30|100.0%|0.142|69.076|6,907.580|131.946|0|0|0|7.31e-21|7.847|7,047.372|598.90|
|LaumondRS|30/30|100.0%|0.010|32.092|3,209.184|28.830|0|0|0|6.88e-21|1.831|3,239.846|221.30|
|RTR_TTS|30/30|100.0%|0.016|15.697|1,569.676|23.008|0|0|0|1.40e-19|26.215|1,618.899|60.55|
|Sinusoid_RTR|30/30|100.0%|0.596|49.623|4,962.284|69.329|0|0|0|8.17e-22|17.624|5,049.237|400.74|
|BIAGT|1/1|100.0%|0.033|34.988|3,498.766|40.877|0|0|0|6.43e-21|1.223|3,540.865|251.15|
|BicchiTangents|1/1|100.0%|0.172|15.053|1,505.299|17.749|0|0|0|4.68e-20|2.366|1,525.414|51.28|
|BL_Dijkstra|1/1|100.0%|10.423|121.046|12,104.614|89.730|0|0|0|1,620,666.563|14.579|1,632,875.487|161,834.45|
|CPRM|30/30|100.0%|10.231|45.057|4,505.701|47.862|0|0|0|1.96e-21|131.567|4,685.131|364.63|
|DPGrid|1/1|100.0%|1.176|16.326|1,632.569|18.947|0|0|40,594.666|6.41e-22|72.707|42,318.889|4,096.82|
|GraphBellman|0/1|0.0%|18.277|—|—|—|—|—|—|—|—|—|—|
|HA_CG|1/1|100.0%|0.133|36.018|3,601.842|29.101|0|0|0|4.10e-09|8.164|3,639.106|260.90|
|HJBA|30/30|100.0%|0.187|26.200|2,620.029|31.786|0|0|0|4.99e-21|2.956|2,654.771|163.28|
|OSEHS|0/1|0.0%|97.031|—|—|—|—|—|—|—|—|—|—|
|RRTStarConnect|30/30|100.0%|0.017|25.622|2,562.154|28.050|0|0|0|2.73e-20|2.120|2,592.324|157.08|
|SmoothBiRRT|29/30|96.7%|9.732|40.784|4,078.379|50.461|0|0|0|6.88e-20|6.233|4,135.073|310.08|
|TEB|30/30|100.0%|12.196|25.840|2,584.005|24.027|0|0|0|1.62e-20|8.485|2,616.517|159.48|
|WGRRT|30/30|100.0%|2.207|43.316|4,331.628|49.707|0|0|0|4.26e-19|2.164|4,383.499|334.72|
|AnytimePSRO|1/1|100.0%|5.333|12.653|1,265.297|22.544|0|0|0|0|131.085|1,418.925|40.72|
|BOMP|1/1|100.0%|4.542|14.292|1,429.190|12.224|0|0|0|1.62e-23|18.501|1,459.915|44.78|
|DFTPAV_Path|1/1|100.0%|5.572|19.456|1,945.569|18.433|0|0|0|1.70e-20|4.063|1,968.065|95.18|
|DL_IAPS_PJSO|1/1|100.0%|11.049|35.824|3,582.425|12.360|0|0|5.49e-10|1.63e-20|1.069|3,595.855|256.61|
|Eta3|1/1|100.0%|24.016|12.001|1,200.064|17.600|0|0|0|4.41e-19|10.406|1,228.070|21.79|
|H_OBCA|1/1|100.0%|13.928|11.499|1,149.855|13.710|0|0|0|1.62e-23|1.479|1,165.044|15.54|
|HyperplaneOCP|1/1|100.0%|35.447|9.558|955.799|18.474|0|0|0|1.62e-23|34.083|1,008.356|0|
|IndirectOCP|1/1|100.0%|6.192|9.701|970.086|19.501|0|0|0|0|5,205.920|6,195.508|514.42|
|KinoDeform|30/30|100.0%|1.376|24.917|2,491.697|33.559|0|0|0|0|1.520|2,526.776|150.58|
|LIOM|1/1|100.0%|35.673|20.561|2,056.112|57.598|0|0|0|3.68e-10|119.480|2,233.190|121.47|
|PointPotentialOCP|1/1|100.0%|3.750|9.508|950.827|19.302|0|0|0|5.09e-22|42.096|1,012.225|0.38|
|RITP|1/1|100.0%|0.246|36.739|3,673.858|15.795|0|0|6.45e-21|1.68e-20|0.304|3,689.958|265.94|
|SE2_NMPC|1/1|100.0%|8.321|9.508|950.812|19.302|0|0|0|0|53.425|1,023.539|1.51|
|SLiFS|1/1|100.0%|8.411|23.981|2,398.100|20.859|0|0|0|1.62e-20|100.884|2,519.843|149.90|
|STC|0/1|0.0%|14.370|—|—|—|—|—|—|—|—|—|—|
|TDR_OBCA|1/1|100.0%|3.538|14.282|1,428.154|18.303|0|0|0|1.62e-23|71.379|1,517.836|50.53|
|TPCKC|1/1|100.0%|9.016|9.521|952.118|19.318|0|0|0|0|563.471|1,534.907|52.22|
|TriangleArea|1/1|100.0%|6.179|12.175|1,217.457|27.830|0|0|0|0|261.223|1,506.510|49.40|
|VPF|1/1|100.0%|7.784|15.500|1,550.043|15.965|0|0|0|0|8.915|1,574.923|56.19|
|GuidanceRules|0/1|0.0%|0.004|—|—|—|—|—|—|—|—|—|—|
|FeedbackParking|1/1|100.0%|4.359|46.067|4,606.679|60.535|0|0|8.38e-22|0|3,171.798|7,839.011|677.41|
|NeuralFieldParking|1/1|100.0%|5.069|33.481|3,348.136|41.198|0|0|0|2.06e-16|0.569|3,389.904|236.18|
|HOPE|30/30|100.0%|0.193|19.868|1,986.837|27.885|0|0|0|18,692.210|2.857|20,709.789|1,953.82|

[Case data](cases/Case03.mat) · [Plot data](figures/data/HA_CG_03_01.npz) · [Cost key](#the-seven-cost-terms) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-04)

### Case 04

**Angled · asymmetric mouth.** Two curbs bound an angled approach. The neighboring cars leave unequal clearance on the two sides of the entrance.

![Case 04. HA_CG vehicle footprints and signed reference and tracked speeds.](figures/case-04.png)

**Lowest cost 1,064.560** · IndirectOCP, trial 1. No contact was detected in either check for this run.

|Planner|Solved|Success|Plan s|T s|100T|Smooth|Open|Closed|Start|Goal|Track|Cost|Loss %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BiRRT_HC|30/30|100.0%|0.021|31.292|3,129.219|53.063|0|0|0|2.32e-20|9.199|3,191.481|199.79|
|BiRRT_HCR|30/30|100.0%|0.098|42.533|4,253.269|50.732|0|0|0|3.40e-20|3.771|4,307.773|304.65|
|CC_PRM|30/30|100.0%|0.143|36.853|3,685.293|41.741|0|0|0|7.69e-20|3.045|3,730.078|250.39|
|LamirauxSmooth|30/30|100.0%|0.274|157.153|15,715.252|316.265|0|0|2.53e-25|5.92e-21|11.075|16,042.592|1,406.97|
|LaumondRS|30/30|100.0%|0.009|24.343|2,434.253|26.212|0|0|0|9.48e-21|1.879|2,462.344|131.30|
|RTR_TTS|30/30|100.0%|0.034|14.219|1,421.902|17.247|0|0|0|1.32e-19|66.454|1,505.603|41.43|
|Sinusoid_RTR|30/30|100.0%|0.861|48.256|4,825.562|67.210|0|0|1.97e-22|1.97e-22|18.253|4,911.024|361.32|
|BIAGT|1/1|100.0%|0.083|50.513|5,051.251|59.769|0|0|0|4.34e-21|1.776|5,112.796|380.27|
|BicchiTangents|1/1|100.0%|0.167|21.811|2,181.075|24.516|0|0|0|3.89e-21|2.820|2,208.411|107.45|
|BL_Dijkstra|1/1|100.0%|8.753|97.275|9,727.469|78.032|0|0|0|216,195.284|13.017|226,013.801|21,130.72|
|CPRM|30/30|100.0%|9.909|44.610|4,461.011|49.215|0|0.052|0|3.77e-21|454.711|4,964.989|366.39|
|DPGrid|1/1|100.0%|2.011|16.949|1,694.937|19.266|0|0|787.213|0|114.575|2,615.992|145.73|
|GraphBellman|0/1|0.0%|40.567|—|—|—|—|—|—|—|—|—|—|
|HA_CG|1/1|100.0%|0.158|29.688|2,968.849|27.758|0|0|0|2.71e-09|9.085|3,005.692|182.34|
|HJBA|30/30|100.0%|0.179|27.389|2,738.917|29.502|0|0|0|3.41e-21|2.375|2,770.794|160.28|
|OSEHS|1/1|100.0%|5.110|23.585|2,358.454|26.156|0|0|0|8.40e-21|2.514|2,387.124|124.24|
|RRTStarConnect|30/30|100.0%|0.029|37.247|3,724.734|42.724|0|0|0|9.45e-20|4.099|3,771.557|254.28|
|SmoothBiRRT|29/30|96.7%|21.305|54.310|5,430.977|64.139|0|0|0|7.68e-20|8.682|5,503.798|417.00|
|TEB|30/30|100.0%|15.345|23.803|2,380.292|24.361|0|0|0|7.43e-22|8.232|2,412.885|126.66|
|WGRRT|30/30|100.0%|2.085|58.413|5,841.316|74.515|0|0|0|6.93e-20|2.812|5,918.643|455.97|
|AnytimePSRO|1/1|100.0%|4.188|13.139|1,313.948|23.669|0|0|0|0|155.474|1,493.090|40.25|
|BOMP|1/1|100.0%|11.810|15.112|1,511.224|12.262|0|0|0|0|16.218|1,539.704|44.63|
|DFTPAV_Path|1/1|100.0%|6.856|16.989|1,698.885|19.311|0|0|1.01e-24|4.01e-21|1.059|1,719.255|61.50|
|DL_IAPS_PJSO|1/1|100.0%|22.480|36.203|3,620.341|14.021|0|0|2.05e-21|4.60e-21|1.361|3,635.723|241.52|
|Eta3|1/1|100.0%|43.217|15.094|1,509.365|18.651|0|0|2.53e-25|3.64e-18|1.524|1,529.540|43.68|
|H_OBCA|1/1|100.0%|4.303|12.029|1,202.902|14.217|0|0|0|0|1.580|1,218.699|14.48|
|HyperplaneOCP|1/1|100.0%|4.703|10.167|1,016.665|19.806|0|0|0|0|33.648|1,070.120|0.52|
|IndirectOCP|1/1|100.0%|5.612|10.196|1,019.598|20.165|0|0|0|0|24.798|1,064.560|0|
|KinoDeform|30/30|100.0%|2.199|27.422|2,742.173|32.210|0|0|0|0|1.978|2,776.361|160.80|
|LIOM|1/1|100.0%|14.694|23.642|2,364.230|23.447|0|0|0|1.45e-10|90.083|2,477.760|132.75|
|PointPotentialOCP|0/1|0.0%|94.142|—|—|—|—|—|—|—|—|—|—|
|RITP|1/1|100.0%|0.209|43.766|4,376.644|18.667|0|0|4.16e-21|9.00e-21|0.255|4,395.566|312.90|
|SE2_NMPC|1/1|100.0%|53.760|10.094|1,009.426|21.149|0|0|0|0|83.271|1,113.846|4.63|
|SLiFS|1/1|100.0%|8.274|30.226|3,022.604|19.688|0|0|0|7.43e-22|89.503|3,131.795|194.19|
|STC|1/1|100.0%|5.838|15.413|1,541.343|55.503|0|0|0|0|151.400|1,748.246|64.22|
|TDR_OBCA|1/1|100.0%|7.891|14.519|1,451.899|21.334|0|0.010|0|1.62e-23|166.093|1,639.336|53.99|
|TPCKC|1/1|100.0%|73.393|10.120|1,012.031|20.882|0|0|0|0|298.292|1,331.205|25.05|
|TriangleArea|1/1|100.0%|1.796|13.065|1,306.524|24.951|0|0|0|0|137.162|1,468.637|37.96|
|VPF|1/1|100.0%|1.979|10.628|1,062.816|16.917|0|0|0|0|63.167|1,142.900|7.36|
|GuidanceRules|1/1|100.0%|0.011|16.597|1,659.732|20.408|0|0|0|4.93e-22|8.682|1,688.822|58.64|
|FeedbackParking|1/1|100.0%|6.000|84.730|8,473.048|133.045|0|0|1.01e-24|0|787.793|9,393.887|782.42|
|NeuralFieldParking|1/1|100.0%|6.193|38.618|3,861.779|44.938|0|0|0|1.92e-15|1.617|3,908.334|267.13|
|HOPE|29/30|96.7%|1.196|43.364|4,336.418|60.587|0|0|0|3.43e-05|4.060|4,401.065|313.42|

[Case data](cases/Case04.mat) · [Plot data](figures/data/HA_CG_04_01.npz) · [Cost key](#the-seven-cost-terms) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-05)

### Case 05

**Irregular · four-car pocket.** Four parked vehicles form an irregular pocket. The planner must find a way into the opening while reserving room to align the body.

![Case 05. HA_CG vehicle footprints and signed reference and tracked speeds.](figures/case-05.png)

**Lowest cost 979.568** · HyperplaneOCP, trial 1. No contact was detected in either check for this run.

|Planner|Solved|Success|Plan s|T s|100T|Smooth|Open|Closed|Start|Goal|Track|Cost|Loss %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BiRRT_HC|30/30|100.0%|0.020|27.124|2,712.411|42.713|0|0|0|3.74e-20|8.664|2,763.788|182.14|
|BiRRT_HCR|30/30|100.0%|0.076|37.941|3,794.127|47.943|0|0|0|3.56e-20|4.042|3,846.111|292.63|
|CC_PRM|30/30|100.0%|0.326|39.272|3,927.195|49.807|0|0|0|8.82e-20|2.784|3,979.786|306.28|
|LamirauxSmooth|30/30|100.0%|0.225|114.979|11,497.926|223.668|0|0|0|3.02e-21|13.744|11,735.338|1,098.01|
|LaumondRS|30/30|100.0%|0.011|32.235|3,223.543|30.111|0|0|0|6.52e-21|0.972|3,254.625|232.25|
|RTR_TTS|27/30|90.0%|2.102|234.757|23,475.685|205.570|0|0|0|1.59e-17|1,506.592|25,187.846|2,471.32|
|Sinusoid_RTR|8/30|26.7%|5.120|123.937|12,393.736|333.626|0|0|2.53e-25|6.39e-22|170.100|12,897.462|1,216.65|
|BIAGT|1/1|100.0%|0.026|47.878|4,787.825|49.234|0|0|0|1.54e-21|1.247|4,838.306|393.92|
|BicchiTangents|1/1|100.0%|0.171|21.932|2,193.230|33.663|0|0|0|1.58e-20|0.524|2,227.416|127.39|
|BL_Dijkstra|1/1|100.0%|17.717|32.507|3,250.739|30.619|0|0|0|2,452,526.857|1.813|2,455,810.028|250,603.34|
|CPRM|27/30|90.0%|16.392|39.493|3,949.255|37.504|0|0|0|1.05e-21|211.577|4,198.336|328.59|
|DPGrid|1/1|100.0%|34.303|25.195|2,519.469|24.343|0|0|38,807.867|0|77.626|41,429.305|4,129.34|
|GraphBellman|0/1|0.0%|33.461|—|—|—|—|—|—|—|—|—|—|
|HA_CG|1/1|100.0%|0.905|62.036|6,203.589|43.035|0|0|0|2.02e-09|3.896|6,250.520|538.09|
|HJBA|30/30|100.0%|0.189|29.384|2,938.421|35.041|0|0|0|3.77e-21|2.133|2,975.596|203.77|
|OSEHS|1/1|100.0%|0.099|19.651|1,965.144|22.474|0|0|0|6.73e-21|1.384|1,989.002|103.05|
|RRTStarConnect|30/30|100.0%|0.035|28.669|2,866.896|34.899|0|0|0|1.58e-19|2.784|2,904.578|196.52|
|SmoothBiRRT|17/30|56.7%|56.871|39.104|3,910.352|45.035|0|0|0|5.26e-19|5.202|3,960.590|304.32|
|TEB|30/30|100.0%|15.094|43.032|4,303.182|31.775|0|0|0|9.04e-22|23.075|4,358.032|344.89|
|WGRRT|30/30|100.0%|2.660|50.829|5,082.850|64.254|0|0|0|1.89e-19|1.764|5,148.868|425.63|
|AnytimePSRO|1/1|100.0%|5.069|17.837|1,783.732|16.692|0|0|0|0|154.270|1,954.694|99.55|
|BOMP|1/1|100.0%|5.065|14.290|1,429.047|11.598|0|0|0|1.01e-24|22.699|1,463.344|49.39|
|DFTPAV_Path|1/1|100.0%|10.940|23.930|2,392.950|20.570|0|0|0|1.57e-21|1.661|2,415.182|146.56|
|DL_IAPS_PJSO|1/1|100.0%|14.011|31.247|3,124.691|12.909|0|0|5.90e-19|1.35e-21|1.170|3,138.769|220.42|
|Eta3|1/1|100.0%|20.674|11.150|1,115.044|17.078|0|0|0|2.86e-17|4.238|1,136.360|16.01|
|H_OBCA|1/1|100.0%|9.416|10.986|1,098.553|13.997|0|0|0|4.05e-24|1.346|1,113.896|13.71|
|HyperplaneOCP|1/1|100.0%|12.078|9.225|922.512|18.504|0|0|0|1.01e-24|38.552|979.568|0|
|IndirectOCP|1/1|100.0%|28.354|9.336|933.626|19.323|0|0|0|0|11,166.983|12,119.932|1,137.27|
|KinoDeform|29/30|96.7%|4.049|27.556|2,755.587|42.379|0|0|0|0|1.723|2,799.688|185.81|
|LIOM|1/1|100.0%|10.977|48.197|4,819.685|146.472|0|0|0|1.40e-10|265.851|5,232.007|434.11|
|PointPotentialOCP|0/1|0.0%|93.675|—|—|—|—|—|—|—|—|—|—|
|RITP|1/1|100.0%|0.516|24.700|2,470.039|11.728|0|0|3.96e-21|6.73e-21|0.724|2,482.491|153.43|
|SE2_NMPC|1/1|100.0%|45.297|9.193|919.350|19.136|0|0|0|0|145.092|1,083.578|10.62|
|SLiFS|1/1|100.0%|11.713|47.829|4,782.896|46.909|0|0|0|9.04e-22|226.092|5,055.897|416.14|
|STC|1/1|100.0%|5.235|35.033|3,503.254|50.025|0|0|0|4.05e-24|251.817|3,805.097|288.45|
|TDR_OBCA|1/1|100.0%|4.612|15.588|1,558.766|19.487|0|0|0|4.05e-24|131.736|1,709.989|74.57|
|TPCKC|1/1|100.0%|12.421|9.246|924.575|18.841|0|0|0|0|472.617|1,416.032|44.56|
|TriangleArea|1/1|100.0%|2.645|18.721|1,872.135|29.378|0|0|0|0|168.371|2,069.885|111.31|
|VPF|1/1|100.0%|4.725|14.209|1,420.888|24.465|0|0|0|0|70.167|1,515.520|54.71|
|GuidanceRules|1/1|100.0%|0.037|16.213|1,621.308|20.118|3.691|2.166|0|5.59e-22|14.855|1,662.138|69.68|
|FeedbackParking|0/1|0.0%|3.730|—|—|—|—|—|—|—|—|—|—|
|NeuralFieldParking|1/1|100.0%|6.581|38.114|3,811.422|33.984|0|0|0|8.72e-09|0.828|3,846.234|292.65|
|HOPE|30/30|100.0%|0.176|24.929|2,492.925|31.662|0|0|0|3,692.385|1.104|6,218.076|534.78|

[Case data](cases/Case05.mat) · [Plot data](figures/data/HA_CG_05_01.npz) · [Cost key](#the-seven-cost-terms) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-06)

### Case 06

**Twin pillars · staggered bay entrance.** Two staggered pillars constrain the entrance between parked cars. The vehicle must clear both pillars before it settles against the back wall.

![Case 06. HA_CG vehicle footprints and signed reference and tracked speeds.](figures/case-06.png)

**Lowest cost 1,067.432** · HyperplaneOCP, trial 1. No contact was detected in either check for this run.

|Planner|Solved|Success|Plan s|T s|100T|Smooth|Open|Closed|Start|Goal|Track|Cost|Loss %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BiRRT_HC|30/30|100.0%|0.028|35.755|3,575.515|61.334|0.006|3.66e-04|0|2.43e-20|12.277|3,649.133|241.86|
|BiRRT_HCR|30/30|100.0%|0.079|42.008|4,200.832|57.038|0|0|0|3.12e-20|4.972|4,262.842|299.35|
|CC_PRM|30/30|100.0%|0.137|36.421|3,642.067|45.863|0|0|0|5.55e-20|3.603|3,691.533|245.83|
|LamirauxSmooth|30/30|100.0%|0.256|144.561|14,456.096|281.113|0|0|0|1.36e-21|10.870|14,748.080|1,281.64|
|LaumondRS|30/30|100.0%|0.014|44.793|4,479.350|40.514|0|0|0|8.56e-21|2.025|4,521.889|323.62|
|RTR_TTS|30/30|100.0%|0.026|17.246|1,724.562|23.871|0|0|0|8.29e-20|32.497|1,780.929|66.84|
|Sinusoid_RTR|13/30|43.3%|3.979|89.778|8,977.839|137.595|0|0|1.60e-23|6.15e-21|33.919|9,149.353|757.14|
|BIAGT|1/1|100.0%|0.447|58.056|5,805.642|54.851|0|0|0|3.11e-22|1.787|5,862.280|449.19|
|BicchiTangents|1/1|100.0%|0.194|22.854|2,285.434|25.146|0|0|0|6.27e-21|3.822|2,314.402|116.82|
|BL_Dijkstra|1/1|100.0%|18.614|48.322|4,832.178|38.293|0|0|0|2,682,265.949|2.021|2,687,138.441|251,638.64|
|CPRM|30/30|100.0%|10.789|50.790|5,078.995|51.369|0|0|0|2.10e-21|207.953|5,338.317|400.11|
|DPGrid|1/1|100.0%|4.309|30.674|3,067.437|33.099|0|0|67,879.949|0|146.872|71,127.357|6,563.41|
|GraphBellman|1/1|100.0%|22.179|41.822|4,182.227|37.746|0|0|0|2,178,281.456|1.564|2,182,502.993|204,362.98|
|HA_CG|1/1|100.0%|0.706|87.195|8,719.537|63.064|0|0|0|1.73e-09|5.472|8,788.073|723.29|
|HJBA|30/30|100.0%|0.270|31.164|3,116.378|38.692|0|0|0|6.41e-21|3.371|3,158.441|195.89|
|OSEHS|0/1|0.0%|97.021|—|—|—|—|—|—|—|—|—|—|
|RRTStarConnect|30/30|100.0%|0.043|37.648|3,764.768|46.552|0|0|0|2.29e-20|3.274|3,814.593|257.36|
|SmoothBiRRT|24/30|80.0%|42.883|39.107|3,910.711|45.853|0|0|0|4.36e-19|5.287|3,961.851|271.16|
|TEB|30/30|100.0%|42.329|54.595|5,459.519|42.996|0|0|0|1.11e-20|26.157|5,528.672|417.94|
|WGRRT|30/30|100.0%|2.584|56.952|5,695.186|61.568|0|0|0|2.13e-19|2.865|5,759.619|439.58|
|AnytimePSRO|1/1|100.0%|15.254|16.792|1,679.150|16.360|0|0|0|0|158.981|1,854.491|73.73|
|BOMP|1/1|100.0%|10.069|16.311|1,631.120|11.970|0|0.001|0|0|21.818|1,664.909|55.97|
|DFTPAV_Path|1/1|100.0%|9.837|25.959|2,595.873|28.725|0|0|0|4.60e-20|4.593|2,629.191|146.31|
|DL_IAPS_PJSO|1/1|100.0%|3.122|46.004|4,600.411|17.628|0|0|2.88e-18|4.79e-20|2.075|4,620.114|332.83|
|Eta3|1/1|100.0%|37.862|13.367|1,336.739|23.770|0|0|6.32e-24|4.35e-18|4.017|1,364.526|27.83|
|H_OBCA|1/1|100.0%|31.687|12.113|1,211.312|14.132|0|0|0|1.62e-23|1.666|1,227.110|14.96|
|HyperplaneOCP|1/1|100.0%|39.461|10.330|1,033.025|18.749|0|0|0|1.62e-23|15.658|1,067.432|0|
|IndirectOCP|0/1|0.0%|23.993|—|—|—|—|—|—|—|—|—|—|
|KinoDeform|30/30|100.0%|3.854|35.676|3,567.627|47.743|0|0|0|0|2.332|3,617.702|238.92|
|LIOM|1/1|100.0%|13.590|53.137|5,313.682|100.607|0|0|0|5.97e-11|328.940|5,743.229|438.04|
|PointPotentialOCP|1/1|100.0%|40.955|10.291|1,029.088|20.448|0|0|0|9.86e-23|41.611|1,091.146|2.22|
|RITP|1/1|100.0%|0.176|32.809|3,280.930|18.466|0|0|1.01e-21|5.42e-20|0.822|3,300.218|209.17|
|SE2_NMPC|0/1|0.0%|92.134|—|—|—|—|—|—|—|—|—|—|
|SLiFS|1/1|100.0%|9.041|59.081|5,908.057|23.071|0|0|0|1.11e-20|380.475|6,311.603|491.29|
|STC|1/1|100.0%|7.161|36.934|3,693.392|40.479|0|0|0|1.62e-23|408.751|4,142.622|288.09|
|TDR_OBCA|1/1|100.0%|42.737|20.753|2,075.338|19.299|0|0|0|1.62e-23|127.190|2,221.827|108.15|
|TPCKC|1/1|100.0%|47.135|11.911|1,191.139|15.630|0|0|0|0|43.629|1,250.398|17.14|
|TriangleArea|1/1|100.0%|7.914|18.099|1,809.887|25.431|0|0|0|0|164.626|1,999.945|87.36|
|VPF|1/1|100.0%|11.079|23.026|2,302.583|33.673|0|0|0|0|44.316|2,380.571|123.02|
|GuidanceRules|0/1|0.0%|0.002|—|—|—|—|—|—|—|—|—|—|
|FeedbackParking|0/1|0.0%|7.971|—|—|—|—|—|—|—|—|—|—|
|NeuralFieldParking|1/1|100.0%|5.185|37.727|3,772.745|44.106|0|0|0|1.08e-14|1.667|3,818.518|257.73|
|HOPE|30/30|100.0%|0.246|30.224|3,022.387|41.267|0|0|0|6,346.834|1.649|9,412.136|781.76|

[Case data](cases/Case06.mat) · [Plot data](figures/data/HA_CG_06_01.npz) · [Cost key](#the-seven-cost-terms) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-07)

### Case 07

**End bay · wall and side row.** A wall and a row of vehicles border an end bay. This local layout retains five parked vehicles and one wall from TPCAP case 17.

![Case 07. HA_CG vehicle footprints and signed reference and tracked speeds.](figures/case-07.png)

**Lowest cost 915.902** · HyperplaneOCP, trial 1. No contact was detected in either check for this run.

|Planner|Solved|Success|Plan s|T s|100T|Smooth|Open|Closed|Start|Goal|Track|Cost|Loss %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BiRRT_HC|30/30|100.0%|0.009|13.649|1,364.877|22.575|0|0|0|1.64e-21|1.269|1,388.722|51.62|
|BiRRT_HCR|30/30|100.0%|0.178|42.044|4,204.392|55.295|0|0|0|0.001|4.283|4,263.971|365.55|
|CC_PRM|30/30|100.0%|0.097|26.079|2,607.906|32.276|0|0|0|9.743|1.674|2,651.598|189.51|
|LamirauxSmooth|30/30|100.0%|0.207|97.911|9,791.069|189.317|0|0|0|3.74e-21|6.541|9,986.928|990.39|
|LaumondRS|30/30|100.0%|0.008|17.923|1,792.275|20.337|0|0|0|1.25e-21|4.660|1,817.272|98.41|
|RTR_TTS|30/30|100.0%|0.018|27.296|2,729.632|26.431|0|0|0|8.31e-19|121.030|2,877.092|214.13|
|Sinusoid_RTR|30/30|100.0%|1.047|62.530|6,253.042|91.485|0|0|0|5.11e-22|23.896|6,368.423|595.32|
|BIAGT|1/1|100.0%|0.017|28.843|2,884.269|36.054|0|0|0|4.98e-20|1.381|2,921.704|219.00|
|BicchiTangents|1/1|100.0%|0.179|20.486|2,048.560|27.524|0|0|0|1.12e-20|2.749|2,078.833|126.97|
|BL_Dijkstra|1/1|100.0%|25.113|236.073|23,607.336|165.431|0|0|0|241,292.601|8.258|265,073.626|28,841.26|
|CPRM|30/30|100.0%|12.394|19.185|1,918.481|20.726|0|0|0|7.72e-21|852.792|2,791.999|204.84|
|DPGrid|1/1|100.0%|2.594|23.347|2,334.706|30.993|0|0|26,703.132|1.97e-23|189.975|29,258.806|3,094.53|
|GraphBellman|0/1|0.0%|26.399|—|—|—|—|—|—|—|—|—|—|
|HA_CG|1/1|100.0%|0.671|32.449|3,244.859|35.972|0|0|0|5.74e-10|10.283|3,291.115|259.33|
|HJBA|30/30|100.0%|0.179|28.023|2,802.323|36.097|0|0|0|8.59e-21|2.780|2,841.200|210.21|
|OSEHS|1/1|100.0%|0.277|26.893|2,689.346|36.269|0|0|0|2.58e-21|2.401|2,728.016|197.85|
|RRTStarConnect|30/30|100.0%|0.040|30.381|3,038.062|40.409|0|0|0|1.10e-20|3.586|3,082.058|236.51|
|SmoothBiRRT|27/30|90.0%|36.560|52.949|5,294.887|62.349|0|0|0|1.96e-20|8.900|5,366.136|485.89|
|TEB|30/30|100.0%|18.999|18.927|1,892.715|19.743|0|0|0|3.74e-21|5.514|1,917.971|109.41|
|WGRRT|30/30|100.0%|2.731|42.966|4,296.572|52.468|0|0|0|5.10e-20|3.424|4,352.464|375.21|
|AnytimePSRO|1/1|100.0%|5.451|10.653|1,065.267|14.039|0|0|0|0|70.939|1,150.245|25.59|
|BOMP|1/1|100.0%|6.632|13.279|1,327.883|11.551|0|0|0|1.62e-23|7.247|1,346.682|47.03|
|DFTPAV_Path|1/1|100.0%|7.959|13.392|1,339.227|15.987|0|0|0|4.47e-21|15.861|1,371.075|49.70|
|DL_IAPS_PJSO|1/1|100.0%|88.240|33.546|3,354.610|12.495|0|0|4.38e-20|5.76e-21|0.913|3,368.018|267.73|
|Eta3|1/1|100.0%|21.491|11.846|1,184.649|15.854|0|0|0|1.10e-17|2.821|1,203.325|31.38|
|H_OBCA|1/1|100.0%|8.833|10.575|1,057.496|12.053|0|0|0|0|1.279|1,070.828|16.92|
|HyperplaneOCP|1/1|100.0%|6.769|8.682|868.211|16.310|0|0|0|0|31.381|915.902|0|
|IndirectOCP|1/1|100.0%|12.052|8.616|861.586|16.825|0|1.580|0|0|61,827.226|62,707.217|6,746.50|
|KinoDeform|30/30|100.0%|2.886|31.974|3,197.370|47.073|0|0|0|6.56e-25|2.265|3,246.708|254.48|
|LIOM|1/1|100.0%|72.527|22.718|2,271.847|63.391|0|0|0|13.390|108.435|2,457.062|168.27|
|PointPotentialOCP|1/1|100.0%|10.606|8.647|864.714|16.807|0|0|0|3.17e-21|81.112|962.632|5.10|
|RITP|1/1|100.0%|0.080|20.719|2,071.873|11.537|0|0|1.37e-21|5.80e-21|0.611|2,084.022|127.54|
|SE2_NMPC|1/1|100.0%|13.798|8.647|864.698|16.808|0|0|0|0|98.579|980.085|7.01|
|SLiFS|1/1|100.0%|29.369|27.054|2,705.379|32.363|0|0|0|3.74e-21|118.680|2,856.422|211.87|
|STC|1/1|100.0%|5.663|20.988|2,098.818|56.643|0|0|0|0|148.989|2,304.451|151.60|
|TDR_OBCA|1/1|100.0%|60.340|13.638|1,363.826|24.111|0|0|0|1.10e-16|198.992|1,586.929|73.26|
|TPCKC|1/1|100.0%|5.672|8.653|865.292|16.798|0|0|0|0|1,185.738|2,067.828|125.77|
|TriangleArea|1/1|100.0%|3.117|10.571|1,057.068|14.436|0|0|0|0|69.535|1,141.039|24.58|
|VPF|1/1|100.0%|5.470|12.195|1,219.536|14.860|0|0|0|0|10.671|1,245.067|35.94|
|GuidanceRules|0/1|0.0%|0.002|—|—|—|—|—|—|—|—|—|—|
|FeedbackParking|0/1|0.0%|0.043|—|—|—|—|—|—|—|—|—|—|
|NeuralFieldParking|1/1|100.0%|5.276|29.023|2,902.326|36.534|0|0|0|5.06e-10|2.870|2,941.730|221.18|
|HOPE|29/30|96.7%|1.255|28.795|2,879.528|46.143|0|1.18e-04|0|16,316.255|3.905|19,245.832|2,001.30|

[Case data](cases/Case07.mat) · [Plot data](figures/data/HA_CG_07_01.npz) · [Cost key](#the-seven-cost-terms) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-08)

### Case 08

**Post enclosure · protected parking pocket.** Six separate posts surround the pocket. The gaps remain open, so the path of a vehicle corner matters as much as the rear-axle path.

![Case 08. HA_CG vehicle footprints and signed reference and tracked speeds.](figures/case-08.png)

**Lowest cost 1,301.910** · HyperplaneOCP, trial 1. No contact was detected in either check for this run.

|Planner|Solved|Success|Plan s|T s|100T|Smooth|Open|Closed|Start|Goal|Track|Cost|Loss %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BiRRT_HC|30/30|100.0%|0.017|31.915|3,191.480|52.661|0|0|0|2.02e-20|9.136|3,253.277|149.88|
|BiRRT_HCR|30/30|100.0%|0.055|44.172|4,417.174|60.004|0|0|0|3.43e-20|5.083|4,482.262|244.28|
|CC_PRM|30/30|100.0%|0.099|36.534|3,653.434|47.809|0|0|0|4.36e-20|2.945|3,704.187|184.52|
|LamirauxSmooth|30/30|100.0%|0.180|83.945|8,394.475|150.015|0|0|0|2.23e-20|17.321|8,561.812|557.63|
|LaumondRS|30/30|100.0%|0.011|25.866|2,586.594|31.322|0|0|0|1.05e-20|1.941|2,619.856|101.23|
|RTR_TTS|30/30|100.0%|0.041|39.035|3,903.521|17.757|0|0|0|8.37e-19|54.550|3,975.827|205.38|
|Sinusoid_RTR|6/30|20.0%|2.111|100.198|10,019.827|172.658|0|0|5.00e-23|4.64e-22|45.111|10,237.596|686.35|
|BIAGT|0/1|0.0%|97.059|—|—|—|—|—|—|—|—|—|—|
|BicchiTangents|1/1|100.0%|0.190|28.378|2,837.819|34.508|0|0|0|1.27e-20|2.516|2,874.844|120.82|
|BL_Dijkstra|1/1|100.0%|12.509|103.339|10,333.867|85.235|0|0|0|1,080,012.156|14.880|1,090,446.138|83,657.41|
|CPRM|30/30|100.0%|8.883|62.937|6,293.698|66.243|0|0|0|1.30e-21|254.375|6,614.316|408.05|
|DPGrid|1/1|100.0%|28.893|29.589|2,958.855|41.257|0|0|47,005.980|0|2,273.536|52,279.629|3,915.61|
|GraphBellman|0/1|0.0%|18.130|—|—|—|—|—|—|—|—|—|—|
|HA_CG|1/1|100.0%|0.709|31.383|3,138.259|39.361|0|0|0|1.51e-07|17.918|3,195.538|145.45|
|HJBA|30/30|100.0%|0.369|41.308|4,130.795|51.407|0|0|0|5.03e-21|2.343|4,184.545|221.42|
|OSEHS|1/1|100.0%|11.883|28.564|2,856.419|34.430|0|0|0|2.35e-21|2.342|2,893.192|122.23|
|RRTStarConnect|30/30|100.0%|0.053|35.094|3,509.432|50.506|0|0|0|8.13e-21|3.614|3,563.552|173.72|
|SmoothBiRRT|30/30|100.0%|9.359|42.466|4,246.590|58.123|0|0|0|1.30e-20|7.472|4,312.184|231.22|
|TEB|30/30|100.0%|19.323|26.298|2,629.827|36.610|0|0|0|5.77e-21|13.161|2,679.598|105.82|
|WGRRT|30/30|100.0%|0.116|44.941|4,494.120|60.164|0|0|0|7.02e-21|3.534|4,557.818|250.09|
|AnytimePSRO|1/1|100.0%|9.856|14.030|1,402.972|30.317|0|0|0|0|225.416|1,658.705|27.41|
|BOMP|1/1|100.0%|7.741|18.581|1,858.119|24.620|0|0|0|0|61.012|1,943.751|49.30|
|DFTPAV_Path|1/1|100.0%|18.377|41.997|4,199.720|37.279|0|0|0|1.02e-20|7.163|4,244.162|226.00|
|DL_IAPS_PJSO|1/1|100.0%|7.134|50.561|5,056.060|28.172|0|0|1.18e-20|7.12e-21|4.869|5,089.102|290.90|
|Eta3|0/1|0.0%|95.419|—|—|—|—|—|—|—|—|—|—|
|H_OBCA|1/1|100.0%|14.399|15.792|1,579.217|20.566|0|0.015|0|0|16.354|1,616.151|24.14|
|HyperplaneOCP|1/1|100.0%|44.219|12.541|1,254.092|31.804|0|0|0|2.53e-25|16.014|1,301.910|0|
|IndirectOCP|0/1|0.0%|38.566|—|—|—|—|—|—|—|—|—|—|
|KinoDeform|29/30|96.7%|3.965|42.404|4,240.382|68.983|0|0|0|0|2.362|4,311.727|231.18|
|LIOM|1/1|100.0%|11.592|24.879|2,487.870|44.486|0|0|0|1.59e-10|123.463|2,655.819|103.99|
|PointPotentialOCP|0/1|0.0%|94.393|—|—|—|—|—|—|—|—|—|—|
|RITP|1/1|100.0%|0.174|49.027|4,902.712|29.596|0|0|1.82e-21|6.98e-21|0.421|4,932.729|278.88|
|SE2_NMPC|0/1|0.0%|92.082|—|—|—|—|—|—|—|—|—|—|
|SLiFS|1/1|100.0%|8.201|32.335|3,233.514|29.094|0|0|0|5.77e-21|149.513|3,412.121|162.09|
|STC|1/1|100.0%|7.428|14.857|1,485.682|34.377|0|0|0|0|746.727|2,266.787|74.11|
|TDR_OBCA|1/1|100.0%|40.035|23.797|2,379.715|27.358|0|0|0|9.10e-24|891.191|3,298.264|153.34|
|TPCKC|1/1|100.0%|34.451|12.498|1,249.775|32.806|0|0|0|0|3,056.711|4,339.292|233.30|
|TriangleArea|1/1|100.0%|6.800|14.007|1,400.720|31.403|0|0|0|0|141.176|1,573.298|20.85|
|VPF|1/1|100.0%|8.893|19.228|1,922.831|24.643|0|0|0|0|416.377|2,363.851|81.57|
|GuidanceRules|1/1|100.0%|0.021|16.913|1,691.261|21.212|85.366|8.325|0|2.15e-21|2.502|1,808.666|38.92|
|FeedbackParking|0/1|0.0%|12.986|—|—|—|—|—|—|—|—|—|—|
|NeuralFieldParking|1/1|100.0%|3.138|30.117|3,011.725|35.374|0|0|0|5.27e-18|1.337|3,048.436|134.15|
|HOPE|30/30|100.0%|0.191|29.986|2,998.647|45.096|0|0|0|9,338.319|3.482|12,385.543|851.34|

[Case data](cases/Case08.mat) · [Plot data](figures/data/HA_CG_08_01.npz) · [Cost key](#the-seven-cost-terms) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-09)

### Case 09

**Pillar choice · two-sided parking approach.** A pillar interrupts the approach to a curbside slot. The open apron allows approaches on either side of the pillar.

![Case 09. HA_CG vehicle footprints and signed reference and tracked speeds.](figures/case-09.png)

**Lowest cost 1,881.979** · GuidanceRules, trial 1. This run had contact at 129/426 submitted poses and 2,740/18,319 executed frames. **Lowest cost with no detected contact 2,305.781** · BiRRT_HCR, trial 20.

|Planner|Solved|Success|Plan s|T s|100T|Smooth|Open|Closed|Start|Goal|Track|Cost|Loss %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BiRRT_HC|30/30|100.0%|0.035|39.573|3,957.345|65.130|0|0|0|5.42e-20|12.138|4,034.613|114.38|
|BiRRT_HCR|30/30|100.0%|0.120|55.799|5,579.944|71.905|0|0|0|4.84e-20|7.902|5,659.751|200.73|
|CC_PRM|30/30|100.0%|0.224|47.691|4,769.120|57.102|0|0|0|5.39e-20|4.094|4,830.316|156.66|
|LamirauxSmooth|30/30|100.0%|13.785|61.401|6,140.118|166.250|0|0|0|4.51e-21|11.392|6,317.760|235.70|
|LaumondRS|30/30|100.0%|0.021|72.704|7,270.350|70.956|0|0|0|5.49e-21|1.160|7,342.466|290.15|
|RTR_TTS|20/30|66.7%|6.867|213.495|21,349.493|222.301|0|0.001|0|3.58e-14|3,037.365|24,609.160|1,207.62|
|Sinusoid_RTR|9/30|30.0%|4.119|137.426|13,742.565|265.377|0|0|2.28e-23|1.40e-22|89.934|14,097.876|649.10|
|BIAGT|1/1|100.0%|12.522|65.540|6,553.985|79.654|0|0|0|1.23e-21|1.002|6,634.640|252.54|
|BicchiTangents|1/1|100.0%|0.228|30.324|3,032.434|30.503|0|0|0|5.63e-21|0.662|3,063.599|62.79|
|BL_Dijkstra|1/1|100.0%|21.489|43.538|4,353.760|40.255|0|0|0|1,673,541.016|1.577|1,677,936.607|89,058.10|
|CPRM|30/30|100.0%|20.499|60.759|6,075.935|63.909|0|0|0|1.67e-21|198.039|6,337.884|236.77|
|DPGrid|1/1|100.0%|35.196|22.826|2,282.604|25.390|0|0|4,234.518|1.97e-23|76.818|6,619.330|251.72|
|GraphBellman|0/1|0.0%|24.367|—|—|—|—|—|—|—|—|—|—|
|HA_CG|1/1|100.0%|1.026|93.895|9,389.488|86.070|0|0|0|4.58e-10|2.058|9,477.616|403.60|
|HJBA|30/30|100.0%|3.502|52.033|5,203.299|49.437|0|0|0|5.33e-21|1.462|5,254.199|179.18|
|OSEHS|1/1|100.0%|4.682|34.401|3,440.128|39.056|0|0|0|5.68e-21|2.320|3,481.504|84.99|
|RRTStarConnect|30/30|100.0%|0.077|53.941|5,394.141|65.475|0|0|0|1.58e-17|5.691|5,465.307|190.40|
|SmoothBiRRT|23/30|76.7%|40.837|54.887|5,488.717|70.758|0|0|0|1.63e-20|9.655|5,569.130|195.92|
|TEB|30/30|100.0%|23.193|59.210|5,921.026|61.808|0|0|0|6.02e-21|45.408|6,028.241|220.31|
|WGRRT|30/30|100.0%|0.826|66.494|6,649.390|91.184|0|0|0|4.17e-19|2.933|6,743.507|258.32|
|AnytimePSRO|1/1|100.0%|6.019|32.013|3,201.334|29.894|0|0.262|0|0|526.918|3,758.408|99.71|
|BOMP|1/1|100.0%|7.359|28.920|2,892.024|26.908|0|0.555|0|0|1,299.064|4,218.551|124.16|
|DFTPAV_Path|1/1|100.0%|23.128|39.542|3,954.213|49.474|0.750|0.059|4.05e-24|2.28e-21|2.478|4,006.974|112.91|
|DL_IAPS_PJSO|1/1|100.0%|47.505|62.754|6,275.354|39.693|0|0|1.14e-20|7.01e-21|6.261|6,321.308|235.89|
|Eta3|0/1|0.0%|97.003|—|—|—|—|—|—|—|—|—|—|
|H_OBCA|1/1|100.0%|11.323|24.787|2,478.742|26.324|0|0.021|0|4.05e-24|11.345|2,516.431|33.71|
|HyperplaneOCP|0/1|0.0%|91.229|—|—|—|—|—|—|—|—|—|—|
|IndirectOCP|0/1|0.0%|46.109|—|—|—|—|—|—|—|—|—|—|
|KinoDeform|29/30|96.7%|5.681|37.382|3,738.241|55.233|0|0|0|6.79e-25|2.478|3,795.952|101.70|
|LIOM|1/1|100.0%|39.997|97.390|9,739.018|286.904|0|3.06e-04|0|3.23e-10|1,881.934|11,907.857|532.73|
|PointPotentialOCP|0/1|0.0%|102.574|—|—|—|—|—|—|—|—|—|—|
|RITP|1/1|100.0%|0.603|61.116|6,111.595|40.745|0|0.003|9.35e-22|3.81e-21|0.808|6,153.150|226.95|
|SE2_NMPC|0/1|0.0%|92.014|—|—|—|—|—|—|—|—|—|—|
|SLiFS|1/1|100.0%|14.530|62.357|6,235.729|71.979|0|0.002|0|6.02e-21|527.236|6,834.946|263.18|
|STC|1/1|100.0%|10.320|44.057|4,405.688|99.880|0|0|0|4.05e-24|525.948|5,031.516|167.35|
|TDR_OBCA|0/1|0.0%|91.591|—|—|—|—|—|—|—|—|—|—|
|TPCKC|0/1|0.0%|82.602|—|—|—|—|—|—|—|—|—|—|
|TriangleArea|1/1|100.0%|1.602|33.149|3,314.863|60.593|0|0.064|0|0|648.115|4,023.636|113.80|
|VPF|1/1|100.0%|5.511|30.756|3,075.606|31.923|0|0|0|0|65.699|3,173.228|68.61|
|GuidanceRules|1/1|100.0%|0.018|18.248|1,824.845|20.075|30.282|1.496|0|2.53e-21|5.282|1,881.979|0|
|FeedbackParking|0/1|0.0%|0.168|—|—|—|—|—|—|—|—|—|—|
|NeuralFieldParking|1/1|100.0%|8.127|63.672|6,367.177|95.237|0|0|0|1.48e-16|2.270|6,464.684|243.50|
|HOPE|30/30|100.0%|3.945|717.418|71,741.774|1,848.176|0|1.49e-04|0|4,998.486|379.102|78,967.538|4,095.98|

[Case data](cases/Case09.mat) · [Plot data](figures/data/HA_CG_09_01.npz) · [Cost key](#the-seven-cost-terms) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-10)

### Case 10

**Wall-side bay · parking at aisle end.** A side wall bounds the bay at the end of the aisle. The goal leaves about 0.51 m behind the vehicle at the back wall.

![Case 10. HA_CG vehicle footprints and signed reference and tracked speeds.](figures/case-10.png)

**Lowest cost 1,298.464** · IndirectOCP, trial 1. No contact was detected in either check for this run.

|Planner|Solved|Success|Plan s|T s|100T|Smooth|Open|Closed|Start|Goal|Track|Cost|Loss %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BiRRT_HC|30/30|100.0%|0.039|55.731|5,573.128|93.023|0|0|0|1.01e-19|17.345|5,683.496|337.71|
|BiRRT_HCR|30/30|100.0%|0.158|71.317|7,131.702|91.306|0|0|0|1.06e-19|7.997|7,231.005|456.89|
|CC_PRM|30/30|100.0%|0.461|53.166|5,316.642|62.684|0|0|0|2.83e-19|4.758|5,384.084|314.65|
|LamirauxSmooth|30/30|100.0%|0.127|55.758|5,575.783|102.076|0|0|2.53e-25|6.77e-21|9.069|5,686.928|337.97|
|LaumondRS|30/30|100.0%|0.012|32.397|3,239.656|30.182|0|0|0|2.16e-20|1.632|3,271.470|151.95|
|RTR_TTS|30/30|100.0%|0.032|60.261|6,026.148|25.121|0|0|0|5.50e-19|138.097|6,189.367|376.67|
|Sinusoid_RTR|8/30|26.7%|6.141|125.365|12,536.471|203.348|0|0|3.70e-22|9.18e-21|52.285|12,792.104|885.17|
|BIAGT|1/1|100.0%|3.717|69.591|6,959.079|55.019|0|0|0|8.77e-21|1.168|7,015.266|440.27|
|BicchiTangents|1/1|100.0%|0.205|42.102|4,210.199|54.082|0|0|0|2.25e-19|2.038|4,266.319|228.57|
|BL_Dijkstra|1/1|100.0%|7.598|45.040|4,504.017|35.492|0|0|0|989,790.019|17.901|994,347.429|76,478.75|
|CPRM|30/30|100.0%|10.080|79.212|7,921.193|81.601|0|0|2.53e-25|1.46e-21|178.535|8,181.329|530.08|
|DPGrid|1/1|100.0%|2.649|25.031|2,503.098|21.965|0|0|92,101.985|0|249.204|94,876.252|7,206.81|
|GraphBellman|0/1|0.0%|23.417|—|—|—|—|—|—|—|—|—|—|
|HA_CG|1/1|100.0%|1.383|92.863|9,286.321|69.953|0|0|0|2.16e-10|3.428|9,359.702|620.83|
|HJBA|30/30|100.0%|0.984|48.874|4,887.406|44.861|0|0|0|3.68e-21|1.629|4,933.897|279.98|
|OSEHS|0/1|0.0%|97.039|—|—|—|—|—|—|—|—|—|—|
|RRTStarConnect|30/30|100.0%|0.112|68.182|6,818.244|82.243|0|0|0|8.44e-20|7.579|6,908.066|432.02|
|SmoothBiRRT|12/30|40.0%|75.445|55.368|5,536.849|67.224|0|0|0|3.27e-20|10.683|5,614.757|332.42|
|TEB|30/30|100.0%|33.925|64.802|6,480.225|50.337|0|0|0|1.53e-20|32.940|6,563.502|405.48|
|WGRRT|29/30|96.7%|3.754|62.419|6,241.891|73.836|0|0|0|3.28e-19|4.933|6,320.661|386.78|
|AnytimePSRO|1/1|100.0%|4.867|26.540|2,654.006|18.000|0|0|0|0|253.779|2,925.785|125.33|
|BOMP|1/1|100.0%|5.219|24.244|2,424.369|14.951|0|0.005|0|0|247.593|2,686.919|106.93|
|DFTPAV_Path|1/1|100.0%|9.272|38.757|3,875.748|36.490|0|0|2.53e-25|7.54e-21|6.573|3,918.811|201.80|
|DL_IAPS_PJSO|1/1|100.0%|0.844|47.032|4,703.155|24.469|0|0|5.92e-21|7.47e-21|2.939|4,730.562|264.32|
|Eta3|1/1|100.0%|70.671|17.167|1,716.716|32.514|0|0.008|2.53e-25|2.44e-17|1.898|1,751.135|34.86|
|H_OBCA|1/1|100.0%|8.422|18.003|1,800.268|22.104|0|0.015|0|1.62e-23|6.281|1,828.668|40.83|
|HyperplaneOCP|0/1|0.0%|91.329|—|—|—|—|—|—|—|—|—|—|
|IndirectOCP|1/1|100.0%|28.289|11.673|1,167.313|21.458|0|0|0|0|109.692|1,298.464|0|
|KinoDeform|29/30|96.7%|7.311|40.273|4,027.278|54.984|0|0|0|7.47e-24|2.748|4,085.010|214.60|
|LIOM|1/1|100.0%|86.385|100.000|9,999.999|315.920|0|0|0|2.12e-11|2,085.486|12,401.406|855.08|
|PointPotentialOCP|0/1|0.0%|100.112|—|—|—|—|—|—|—|—|—|—|
|RITP|1/1|100.0%|0.298|42.021|4,202.082|23.329|0|0|8.32e-22|2.66e-21|0.865|4,226.276|225.48|
|SE2_NMPC|0/1|0.0%|92.774|—|—|—|—|—|—|—|—|—|—|
|SLiFS|1/1|100.0%|13.043|67.302|6,730.213|70.859|0|0|0|1.53e-20|546.802|7,347.874|465.89|
|STC|0/1|0.0%|9.024|—|—|—|—|—|—|—|—|—|—|
|TDR_OBCA|1/1|100.0%|10.172|26.132|2,613.173|31.858|0|0.039|0|6.47e-23|411.390|3,056.459|135.39|
|TPCKC|0/1|0.0%|99.512|—|—|—|—|—|—|—|—|—|—|
|TriangleArea|1/1|100.0%|1.691|26.750|2,674.980|37.769|0|0|0|0|334.823|3,047.571|134.71|
|VPF|1/1|100.0%|3.602|22.546|2,254.569|32.208|0|0|0|0|62.762|2,349.539|80.95|
|GuidanceRules|1/1|100.0%|0.017|17.313|1,731.263|18.722|54.342|2.697|0|2.94e-21|17.974|1,824.997|40.55|
|FeedbackParking|0/1|0.0%|14.176|—|—|—|—|—|—|—|—|—|—|
|NeuralFieldParking|1/1|100.0%|6.301|53.414|5,341.433|54.697|0|0|0|2.10e-12|0.991|5,397.120|315.65|
|HOPE|24/30|80.0%|6.147|84.522|8,452.167|126.014|0|0|0|15,546.228|5.678|24,130.087|1,758.36|

[Case data](cases/Case10.mat) · [Plot data](figures/data/HA_CG_10_01.npz) · [Cost key](#the-seven-cost-terms) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-11)

### Case 11

**Tandem carport · rear position parking.** The target lies behind an occupied tandem space. Four roof-support columns constrain the approach along the sides of the carport.

![Case 11. HA_CG vehicle footprints and signed reference and tracked speeds.](figures/case-11.png)

**Lowest cost 1,039.331** · TPCKC, trial 1. No contact was detected in either check for this run.

|Planner|Solved|Success|Plan s|T s|100T|Smooth|Open|Closed|Start|Goal|Track|Cost|Loss %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BiRRT_HC|30/30|100.0%|0.033|44.223|4,422.343|76.338|0|0|0|4.94e-20|14.718|4,513.400|334.26|
|BiRRT_HCR|30/30|100.0%|0.095|59.338|5,933.817|76.746|0|0|0|8.80e-20|7.239|6,017.802|479.01|
|CC_PRM|30/30|100.0%|0.143|45.413|4,541.321|58.257|0|0|0|0.473|4.062|4,604.113|342.99|
|LamirauxSmooth|30/30|100.0%|0.226|123.151|12,315.117|236.415|0|0|1.97e-23|1.86e-21|17.459|12,568.990|1,109.33|
|LaumondRS|30/30|100.0%|0.012|38.637|3,863.702|34.165|0|0|0|8.66e-22|0.630|3,898.498|275.10|
|RTR_TTS|30/30|100.0%|0.059|21.995|2,199.467|25.716|0|0|0|2.39e-19|92.368|2,317.551|122.98|
|Sinusoid_RTR|30/30|100.0%|0.331|24.883|2,488.339|35.326|0|0|1.97e-22|3.16e-20|19.659|2,543.325|144.71|
|BIAGT|1/1|100.0%|0.161|39.689|3,968.926|51.333|0|0|0|1.28e-20|0.467|4,020.726|286.86|
|BicchiTangents|1/1|100.0%|0.220|24.695|2,469.525|29.664|0|0|0|7.28e-21|0.530|2,499.719|140.51|
|BL_Dijkstra|1/1|100.0%|19.079|42.260|4,225.988|33.687|0|0|0|728,889.394|0.378|733,149.448|70,440.49|
|CPRM|30/30|100.0%|9.525|44.510|4,450.960|46.428|0|0.014|1.97e-23|2.34e-21|262.074|4,759.476|357.94|
|DPGrid|1/1|100.0%|8.992|25.225|2,522.462|25.223|0|0|42,172.147|0|164.227|44,884.058|4,218.55|
|GraphBellman|0/1|0.0%|16.593|—|—|—|—|—|—|—|—|—|—|
|HA_CG|1/1|100.0%|0.529|39.076|3,907.643|34.212|0|0|0|1.21e-09|1.102|3,942.957|279.37|
|HJBA|30/30|100.0%|1.025|51.449|5,144.869|60.613|0|0|0|3.23e-20|4.503|5,209.985|401.28|
|OSEHS|1/1|100.0%|0.719|24.488|2,448.836|32.867|0|0|0|1.85e-21|0.554|2,482.257|138.83|
|RRTStarConnect|30/30|100.0%|0.085|47.838|4,783.796|61.360|0|0|0|9.65e-20|4.835|4,849.991|366.65|
|SmoothBiRRT|30/30|100.0%|7.753|46.607|4,660.665|56.283|0|0|0|3.37e-20|5.990|4,722.938|354.42|
|TEB|30/30|100.0%|11.137|29.526|2,952.612|28.224|0|0|0|1.44e-20|4.446|2,985.282|187.23|
|WGRRT|28/30|93.3%|6.081|54.978|5,497.830|69.415|0|0|0|3.91e-19|3.546|5,570.791|436.00|
|AnytimePSRO|1/1|100.0%|8.496|11.329|1,132.918|25.962|0|0|0|0|107.106|1,265.986|21.81|
|BOMP|1/1|100.0%|6.048|11.853|1,185.250|21.612|0|0|0|0|15.238|1,222.100|17.59|
|DFTPAV_Path|1/1|100.0%|6.978|19.238|1,923.804|22.087|0|0|1.97e-23|3.22e-21|1.120|1,947.011|87.33|
|DL_IAPS_PJSO|1/1|100.0%|1.659|52.086|5,208.597|21.727|0|0|5.83e-22|4.37e-20|0.628|5,230.952|403.30|
|Eta3|1/1|100.0%|62.329|11.978|1,197.801|21.001|0|0|1.36e-22|2.46e-19|1.774|1,220.575|17.44|
|H_OBCA|1/1|100.0%|8.408|11.110|1,111.004|16.215|0|0|0|6.47e-23|2.026|1,129.244|8.65|
|HyperplaneOCP|0/1|0.0%|90.944|—|—|—|—|—|—|—|—|—|—|
|IndirectOCP|0/1|0.0%|24.437|—|—|—|—|—|—|—|—|—|—|
|KinoDeform|25/30|83.3%|10.762|33.645|3,364.529|51.201|0|0|0|7.88e-25|1.821|3,417.550|228.82|
|LIOM|1/1|100.0%|89.344|60.313|6,031.258|141.868|0|0|0|8.04e-11|870.469|7,043.596|577.70|
|PointPotentialOCP|1/1|100.0%|26.530|27.571|2,757.095|14.025|0|0.016|0|6.16e-23|3.410|2,774.546|166.95|
|RITP|1/1|100.0%|0.197|37.224|3,722.353|19.511|0|0|1.23e-21|4.01e-21|0.380|3,742.244|260.06|
|SE2_NMPC|0/1|0.0%|94.231|—|—|—|—|—|—|—|—|—|—|
|SLiFS|1/1|100.0%|20.455|35.145|3,514.510|66.016|0|0|0|1.44e-20|170.750|3,751.276|260.93|
|STC|0/1|0.0%|11.877|—|—|—|—|—|—|—|—|—|—|
|TDR_OBCA|1/1|100.0%|10.888|23.231|2,323.109|28.584|0|0|0|0|648.585|3,000.278|188.67|
|TPCKC|1/1|100.0%|25.754|8.952|895.207|21.207|0|0|0|0|122.918|1,039.331|0|
|TriangleArea|1/1|100.0%|3.524|11.300|1,130.000|28.967|0|0|0|0|77.916|1,236.883|19.01|
|VPF|1/1|100.0%|2.843|16.227|1,622.681|23.745|0|0|0|0|23.689|1,670.115|60.69|
|GuidanceRules|0/1|0.0%|0.002|—|—|—|—|—|—|—|—|—|—|
|FeedbackParking|0/1|0.0%|4.493|—|—|—|—|—|—|—|—|—|—|
|NeuralFieldParking|1/1|100.0%|1.592|26.380|2,637.974|34.852|0|0|0|2.03e-06|0.618|2,673.445|157.23|
|HOPE|29/30|96.7%|2.404|253.016|25,301.584|508.251|0.007|1.15e-04|0|17,363.817|16.649|43,190.309|4,055.59|

[Case data](cases/Case11.mat) · [Plot data](figures/data/HA_CG_11_01.npz) · [Cost key](#the-seven-cost-terms) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-12)

### Case 12

**Offset doorway · wall-side garage parking.** A 3.6 m opening leads into a garage. Its centerline lies 3.0 m from the wall-side target centerline, requiring lateral repositioning inside.

![Case 12. HA_CG vehicle footprints and signed reference and tracked speeds.](figures/case-12.png)

**Lowest cost 1,195.273** · IndirectOCP, trial 1. No contact was detected in either check for this run.

|Planner|Solved|Success|Plan s|T s|100T|Smooth|Open|Closed|Start|Goal|Track|Cost|Loss %|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BiRRT_HC|30/30|100.0%|0.035|32.111|3,211.098|52.477|0|0|0|1.93e-20|9.982|3,273.556|173.88|
|BiRRT_HCR|30/30|100.0%|0.120|43.551|4,355.150|56.278|0|0|0|2.36e-20|4.670|4,416.097|269.46|
|CC_PRM|30/30|100.0%|1.079|48.975|4,897.524|60.843|0|0|0|7.16e-20|3.511|4,961.878|315.13|
|LamirauxSmooth|30/30|100.0%|0.328|182.364|18,236.439|357.249|0|0|0|2.88e-21|19.920|18,613.608|1,457.27|
|LaumondRS|30/30|100.0%|0.014|36.634|3,663.427|35.564|0|0|0|1.78e-20|1.166|3,700.157|209.57|
|RTR_TTS|19/30|63.3%|8.927|795.888|79,588.800|700.736|0|0|0|7.65e-18|945.614|81,235.151|6,696.37|
|Sinusoid_RTR|3/30|10.0%|5.566|206.683|20,668.343|472.242|0|0|1.32e-22|4.11e-23|158.590|21,299.176|1,681.95|
|BIAGT|1/1|100.0%|3.208|51.516|5,151.649|54.040|0|0|0|4.99e-21|1.174|5,206.864|335.62|
|BicchiTangents|1/1|100.0%|0.212|30.123|3,012.304|31.721|0|0|0|4.27e-20|0.489|3,044.514|154.71|
|BL_Dijkstra|1/1|100.0%|29.621|45.077|4,507.706|44.060|0|0|0|3,061,527.125|1.215|3,066,080.105|256,417.14|
|CPRM|28/30|93.3%|7.117|70.674|7,067.353|76.388|0|0|0|2.52e-21|112.663|7,256.403|507.09|
|DPGrid|1/1|100.0%|11.328|24.794|2,479.375|26.205|0|0|32,311.312|0|69.911|34,886.803|2,818.73|
|GraphBellman|0/1|0.0%|19.430|—|—|—|—|—|—|—|—|—|—|
|HA_CG|1/1|100.0%|0.744|69.600|6,959.995|54.256|0|0|0|9.59e-09|1.794|7,016.046|486.98|
|HJBA|30/30|100.0%|0.321|41.412|4,141.226|41.712|0|0|0|4.86e-21|1.825|4,184.763|250.11|
|OSEHS|1/1|100.0%|15.006|32.037|3,203.667|33.392|0|0|0|1.11e-20|1.294|3,238.354|170.93|
|RRTStarConnect|30/30|100.0%|0.221|41.733|4,173.345|49.739|0|0|0|1.48e-16|3.681|4,226.765|253.62|
|SmoothBiRRT|15/30|50.0%|71.390|44.406|4,440.642|51.762|0|0|0|6.12e-19|4.751|4,497.156|276.25|
|TEB|30/30|100.0%|12.612|59.183|5,918.277|42.978|0|0|0|2.39e-20|48.450|6,009.706|402.79|
|WGRRT|30/30|100.0%|4.167|51.843|5,184.283|63.125|0|0|0|1.05e-18|2.076|5,249.483|339.19|
|AnytimePSRO|1/1|100.0%|13.149|21.535|2,153.502|22.540|0|0|0|0|277.919|2,453.961|105.31|
|BOMP|1/1|100.0%|15.066|17.998|1,799.785|13.137|0|0|0|0|57.497|1,870.419|56.48|
|DFTPAV_Path|1/1|100.0%|33.125|23.923|2,392.320|29.190|0|0|0|2.05e-20|2.532|2,424.042|102.80|
|DL_IAPS_PJSO|1/1|100.0%|28.100|45.446|4,544.641|20.834|0|0|5.17e-21|4.58e-20|2.900|4,568.375|282.20|
|Eta3|1/1|100.0%|58.392|18.244|1,824.446|26.031|0|0.008|2.53e-25|1.96e-21|4.967|1,855.451|55.23|
|H_OBCA|1/1|100.0%|23.952|17.372|1,737.240|12.199|0|0.015|0|6.47e-23|6.248|1,755.701|46.89|
|HyperplaneOCP|0/1|0.0%|91.157|—|—|—|—|—|—|—|—|—|—|
|IndirectOCP|1/1|100.0%|22.172|11.537|1,153.672|22.093|0|0|0|0|19.508|1,195.273|0|
|KinoDeform|27/30|90.0%|10.101|39.780|3,977.958|61.674|0|0|0|0|2.179|4,041.810|238.15|
|LIOM|1/1|100.0%|57.571|61.712|6,171.210|203.925|0|0|0|2.52e-10|520.514|6,895.650|476.91|
|PointPotentialOCP|0/1|0.0%|93.185|—|—|—|—|—|—|—|—|—|—|
|RITP|1/1|100.0%|0.230|54.857|5,485.706|25.188|0|0|2.28e-22|2.02e-20|0.375|5,511.270|361.09|
|SE2_NMPC|0/1|0.0%|95.444|—|—|—|—|—|—|—|—|—|—|
|SLiFS|1/1|100.0%|11.985|63.341|6,334.058|82.774|0|0|0|2.39e-20|634.662|7,051.494|489.95|
|STC|0/1|0.0%|21.143|—|—|—|—|—|—|—|—|—|—|
|TDR_OBCA|1/1|100.0%|84.081|20.344|2,034.385|29.640|0|0|0|1.62e-23|274.108|2,338.133|95.61|
|TPCKC|0/1|0.0%|97.633|—|—|—|—|—|—|—|—|—|—|
|TriangleArea|1/1|100.0%|2.377|22.201|2,220.096|40.986|0|0|0|0|229.869|2,490.951|108.40|
|VPF|1/1|100.0%|6.668|16.267|1,626.704|19.168|0|0|0|0|15.206|1,661.078|38.97|
|GuidanceRules|0/1|0.0%|0.002|—|—|—|—|—|—|—|—|—|—|
|FeedbackParking|0/1|0.0%|9.177|—|—|—|—|—|—|—|—|—|—|
|NeuralFieldParking|1/1|100.0%|4.558|42.793|4,279.310|49.112|0|0|0|6.77e-13|1.907|4,330.329|262.29|
|HOPE|30/30|100.0%|2.188|403.379|40,337.942|721.379|0|0|0|1.97e-05|26.033|41,085.354|3,337.32|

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

[Trial records](results/trials400.json) retain the original planner timings, inputs to the cost function and counts for both contact checks. [Method records](results/methods.json) supply the categories, citations and review membership. [Goal visits](results/goal_visits.json) contain the full-trace goal checks for valid runs. The tables rescore archived outputs and use the recorded NMPC commands. The workbook and the README share the same results.

Run `python results/build_readme.py` to regenerate this page. With Matplotlib installed, `python figures/draw_cases.py` regenerates the twelve current case plots. The [plot files](figures/data) contain the original path (x, y, heading), the 400 optimization poses and timestamps, and 1,501 display samples (time, reference speed, tracked speed, tracked x and y). Collision counts use the original scoring grids. The survey overview is a separate illustration.
