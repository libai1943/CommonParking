"""BOMP starts at the current pose unless an explicit warm start is supplied."""
from collections.abc import Mapping


def seed(data, initial):
    values = dict(initial)
    for j, name in enumerate(("x", "y", "theta"), start=1):
        # Seed all polynomial nodes first. Explicit entries take precedence.
        source = initial.get(name, {})
        overrides = source if isinstance(source, Mapping) else {}
        pose = data["boundary"][j,] if isinstance(source, Mapping) else source
        values[name] = {(i,): pose for i in range(1, int(data["N"]) + 1)}
        values[name].update(overrides)
    return values
