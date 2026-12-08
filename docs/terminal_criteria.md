# Terminal attainment and native stopping rules

Native completion and joint execution success are recorded separately. A native success flag alone does not establish the benchmark terminal tolerance.

## Indexed configuration-cell search

BL-Dijkstra terminates at the prescribed configuration cell. Its signed control primitives reach that cell without an added exact-pose terminal connector. Cell membership permits a residual position/heading error. The common whole-horizon execution tracker has a free terminal pose, so it tracks the submitted reference rather than imposing the desired terminal pose as a hard constraint. Consequently a native goal-cell result can miss the final 1 cm / 1 degree check. The implementation preserves that generator and reports both outcomes.

## Released HOPE policy

The authors' simulator uses intersection area relative to target footprint area as its arrival condition. The current benchmark supplies its own 1 cm per-axis / 1 degree arrival condition while preserving the published SAC0 checkpoint, action mask and near-goal RS fusion. Accepted controls are exported as exact bicycle arcs and evaluated through the same path/execution interface. Model loading is outside online timing; inference and rollout are inside it.

## Shared execution

The execution evaluator supplies physical speed/acceleration/steering/rate bounds, independently integrates controls and checks the full rectangular body. Its free terminal position/heading exposes final alignment rather than enforcing success. Solver completion, terminal attainment and collision-free execution remain separate recorded facts. All unsuccessful prescribed calls remain in the denominator.
