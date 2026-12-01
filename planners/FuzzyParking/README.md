# Fuzzy-parking reconstruction audit

This directory records a feasibility audit, **not an executable planner**. No fuzzy controller has been added to the benchmark dispatcher, and this audit supplies no additional benchmark-family coverage.

## Zhao and Collins (2005), A0347

Source: *Robust automatic parallel parking in tight spaces via fuzzy logic*, Robotics and Autonomous Systems 51, 111–127. DOI: [10.1016/j.robot.2005.01.002](https://doi.org/10.1016/j.robot.2005.01.002). Page numbers below are the one-based pages of the 17-page supplied PDF; journal page = PDF page + 110.

The article gives a concrete three-stage knowledge-based mechanism: forward preparation, fuzzy reverse insertion, and forward posture adjustment, repeating the latter two when required. The published normalization and linguistic rules can be recovered. The complete numerical Ackermann controller cannot be recovered uniquely from the supplied publication.

| Component | Available evidence | Reconstruction status |
|---|---|---|
| Slot coordinate frame | Sections 2.1–2.2, PDF pp. 3–4, Fig. 3 | Explicit rectangular bay and body-center coordinates. |
| Preparation targets | PDF pp. 4–5 | Intermediate center `(0.9 lp, hp + 0.65 b)` and ready center `(lp + 0.5 l, hp + 0.65 b)` are explicit. |
| Reverse inputs | Section 3.3, PDF p. 7 | `xa1 = xa/lp`, `yd1 = yd/hp`, and body heading `theta`; `a` and `d` are left and right rear body corners. |
| Linguistic rules | Tables 1–3, PDF pp. 6, 8 | Three goal-seeking rules, five orientation-adjustment rules, and all 18 reverse rules are legible. The reverse rules are transcribed in `reconstruction_audit.json`. Empty cells are explicitly invalid combinations; they must not be silently filled. |
| Tunable membership-function families | Section 5.1, PDF pp. 12–13 | Triangular/trapezoidal forms and 23-parameter vector are given. |
| Final Ackermann membership values | Figs. 25–28, PDF p. 15 | Curves are visible, but their final breakpoint values are not tabulated. Digitization would produce approximate reconstructed values, not reported exact coefficients. |
| Final output scale `sf` | Section 5.1, PDF p. 13; Section 5.3, PDF p. 14 | `sf` is explicitly one of the 23 optimized parameters and is said to be used in the simulation. Its final numeric value is not reported. The plotted output variable does not identify this separate scale. |
| Fuzzy inference and defuzzification | Sections 3 and 5, PDF pp. 5–8, 12–15 | Memberships and linguistic consequents are described; conjunction, implication, aggregation, and defuzzification operators are not explicitly specified. A MATLAB Fuzzy Logic Toolbox implementation is mentioned on PDF p. 9; toolbox availability alone does not determine the authors' settings. |
| Ackermann model and settings | Equations (8)–(10), PDF p. 14 | Wheelbase `L` is present, but its numerical value is not supplied. The 0.775 m length and 0.325 m width are given. These do not uniquely fix wheelbase. The skid-steer experimental speed of 0.08 m/s on PDF p. 10 is not an explicitly reported Ackermann simulation speed. |
| Switching and completion | Section 3.5, PDF p. 8; Section 4.2, PDF p. 10 | The sequence and physical sonar switching distances are described. The simulation's final-pose tolerance is not numerically specified. The physical experiment switches at 0.15 m front/rear sonar range; this is not automatically a common-vehicle margin. |

The present audit therefore does not select a scale, default inference settings, digitized final coefficients, or an invented alignment segment. Scaling the geometry to CommonParking would be a separate adaptation and would not recover the missing original controller. A new gain-tuning experiment could implement the paper's design methodology, but that is distinct from reproducing its reported final controller and has not been performed here.

## Checks of two other knowledge-based candidates

**Lian, Chiu, and Chiang (1999), A0774, “Parallel Parking a Car-Like Robot Using Fuzzy Gain Scheduling.”** The six-page paper reports sinusoidal reference-path parameter vectors, seven controller gain vectors, the 26-rule path selector, max–min/max selection, and a 4 s scheduling interval (PDF pp. 4–6). However, the low-speed `FLS2` regularization that makes the inverse model usable at zero speed is not numerically closed: the membership neighborhood of `v = 0` is left to performance requirements and the factor `xi` is defined without a fixed value (PDF p. 3). This matters at startup and gear changes. The path-selector graph also gives no complete numerical breakpoint table. A selector-only module would not reproduce the continuous maneuver, because the local tracking realization supplies the connections between the fixed reference templates. No substitute tracking law or path connector has been inserted.

**Nakrani and Joshi (2022), A0225, “A human-like decision intelligence for obstacle avoidance in autonomous vehicle parking.”** The publication supplies its 49-rule parking table, 81-rule obstacle table, membership diagrams, min implication/max aggregation/centroid defuzzification, 1 m/s example speed, and several thresholds (PDF pp. 9–12). Its numerical motion interface remains ambiguous: equations (1)–(3) update position using body heading and a heading rate, whereas the fuzzy output is called a steering angle; a map from that steering angle to heading rate is not supplied (PDF pp. 5, 9–10). Equation (5) instead writes body orientation as `atan(yc/xc)`, which is not generally the independently evolving heading in equations (1)–(3). Finally, the forward/backward post-parking adjustment is illustrated and acknowledged, but its switching/control law is not specified (PDF pp. 9, 12). Treating these as an ordinary bicycle model plus a newly supplied terminal controller would introduce a new implementation mechanism. That correction has not been silently made.

## Outcome

These are publication-level reconstruction limitations, not findings that the methods are invalid or ineffective. The available material supports the review's methodological descriptions. It does not uniquely specify a complete new fuzzy planner under the requested no-invented-parameters/no-fallback constraint.

The separately implemented `GuidanceRules` example retains its documented original-domain validation. It is not counted as successful knowledge-based coverage of the twelve frozen benchmark cases. None of the three fuzzy candidates audited here has generated a new benchmark result.
