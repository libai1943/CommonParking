import numpy as np


def _parts(value):
    return [value] if isinstance(value, dict) else list(value)


def _pose(record):
    return np.column_stack([np.asarray(record[key], dtype=float).reshape(-1) for key in ("x", "y", "theta")])


def _polynomial(coefficients, gear, count):
    parameters = np.linspace(0., 1., count)
    position = np.polynomial.polynomial.polyval(parameters, coefficients).T
    tangent = np.polynomial.polynomial.polyval(parameters, np.polynomial.polynomial.polyder(coefficients)).T
    if np.any(np.linalg.norm(tangent, axis=1) < 1e-12):
        raise ValueError("Undefined tangent at a polynomial configuration")
    heading = np.arctan2(gear * tangent[:, 1], gear * tangent[:, 0])
    return np.column_stack((position, heading))


def _dftpav(diagnostics):
    segments = _parts(diagnostics["native"]["segments"])
    problems = _parts(diagnostics["problem"]["segments"])
    for segment, problem in zip(segments, problems, strict=True):
        coefficients = np.asarray(segment["coefficients"], dtype=float).reshape(-1, 6, 2)
        counts = np.asarray(problem["sampleCounts"], dtype=int).reshape(-1)
        if int(segment["M"]) != len(counts) or segment["gear"] != problem["gear"]:
            raise ValueError("DFT-PAV segment metadata disagree")
        for piece, count in zip(coefficients, counts, strict=True):
            yield _polynomial(piece, segment["gear"], count)


def _eta3(diagnostics, expected):
    pieces = _parts(diagnostics["pieces"])
    size = len(pieces)
    saved = diagnostics["options"].get("segmentIntervals")
    if saved is not None:
        intervals = np.asarray(saved, dtype=int).reshape(-1)
    else:
        initial = np.asarray(diagnostics["initial_variables"], dtype=float).reshape(-1)
        lengths = initial[2 * size:4 * size:2]
        allocation = (expected - 1 - 4 * size) * lengths / lengths.sum()
        intervals = np.floor(allocation).astype(int) + 4
        order = np.argsort(-(allocation % 1.), kind="stable")
        intervals[order[:expected - 1 - intervals.sum()]] += 1
    for piece, count in zip(pieces, intervals, strict=True):
        yield _polynomial(np.asarray(piece["coefficients"], dtype=float), piece["gear"], count + 1)


def extract_timed(result):
    """Return original global time and world poses. Never manufacture timestamps for older outputs."""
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
    elif planner == "DL_IAPS_PJSO":
        blocks = (_pose(maneuver["path"]) for maneuver in _parts(diagnostics["maneuvers"]))
    elif planner == "DFTPAV_Path":
        blocks = _dftpav(diagnostics)
    elif planner == "Eta3":
        blocks = _eta3(diagnostics, expected)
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
