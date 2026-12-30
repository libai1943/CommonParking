import numpy as np


def _parts(value):
    return [value] if isinstance(value, dict) else list(value)


def _pose(record):
    return np.column_stack([np.asarray(record[key], dtype=float).reshape(-1) for key in ("x", "y", "theta")])


def extract_timed(result):
    """Return the submitted global clock and world poses."""
    native = result["diagnostics"]["optimization_mesh"]
    poses = extract(result)
    times = np.asarray(native["t"], dtype=float).reshape(-1)
    if abs(times[0]) > 1e-10 or not np.allclose(np.diff(times), times[-1] / 399, atol=1e-10, rtol=0):
        raise ValueError(f"{result['planner']} does not use a single global clock")
    return times, poses


def extract(result, expected=400):
    """Return unique native collision poses in world coordinates from a simplified MATLAB result."""
    planner = result["planner"]
    diagnostics = result["diagnostics"]
    if "optimization_mesh" in diagnostics:
        native = diagnostics["optimization_mesh"]
        knots = np.asarray(native["poses"], dtype=float)
        times = np.asarray(native["t"], dtype=float).reshape(-1)
        counts = np.asarray(native["phase_counts"], dtype=int).reshape(-1)
        steps = np.asarray(native["phase_step_s"], dtype=float).reshape(-1)
        if (knots.shape != (expected, 3) or times.size != expected
                or not np.isfinite(knots).all() or not np.isfinite(times).all()
                or np.any(counts < 2) or np.any(steps <= 0)
                or np.sum(counts - 1) != expected - 1
                or not np.allclose(np.diff(times), np.repeat(steps, counts - 1), atol=1e-11, rtol=1e-10)):
            raise ValueError(f"{planner} invalid native optimization mesh")
        return knots
    if planner == "RITP":
        blocks = (_pose(phase["geometry"]) for phase in _parts(diagnostics["phases"]))
    else:
        raise ValueError(f"No native spatial mesh for {planner}")
    poses = []
    for block in blocks:
        if poses:
            gap = block[0] - poses[-1][-1]
            if np.linalg.norm(gap[:2]) > 1e-5 or abs(np.arctan2(np.sin(gap[2]), np.cos(gap[2]))) > 1e-5:
                raise ValueError(f"{planner} has a discontinuous join: {gap}")
            block = block[1:]
        poses.append(block)
    mesh = np.vstack(poses)
    if mesh.shape != (expected, 3) or not np.isfinite(mesh).all():
        raise ValueError(f"{planner}: expected {expected} finite configurations, received {mesh.shape}")
    return mesh
