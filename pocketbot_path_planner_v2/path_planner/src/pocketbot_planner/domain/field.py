"""Supported A3 field graph definitions.

Current topology is a first-pass orthogonal graph with 3 rows and 4 or 5
columns. Verify node/edge coordinates against the printed templates before
using it for physical robot plans.
"""
from dataclasses import dataclass


@dataclass(frozen=True)
class Field:
    field_id: str
    rows: int
    columns: int
    nodes: tuple[str, ...]
    edges: tuple[tuple[str, str], ...]
    goals: tuple[str, ...]

    def neighbors(self, node: str) -> tuple[str, ...]:
        out = []
        for a, b in self.edges:
            if a == node:
                out.append(b)
            elif b == node:
                out.append(a)
        return tuple(out)

    def xy(self, node: str) -> tuple[int, int]:
        value = int(node[1:])
        # The portrait field presents each index column vertically. Keep the
        # graph coordinates aligned with the rendered map: E is right, S down.
        return value // self.columns, value % self.columns


def _make(field_id: str, columns: int) -> Field:
    rows = 3
    nodes = tuple(f"n{i:02d}" for i in range(rows * columns))
    edges = []
    for y in range(rows):
        for x in range(columns):
            here = f"n{y * columns + x:02d}"
            if x + 1 < columns:
                edges.append((here, f"n{y * columns + x + 1:02d}"))
            if y + 1 < rows:
                edges.append((here, f"n{(y + 1) * columns + x:02d}"))
    # Goals are on the visually bottom row of the portrait map (last index in
    # each vertical node column), e.g. n03, n07, n11 for the 3x4 field.
    goals = tuple(f"n{row * columns + columns - 1:02d}" for row in range(rows))
    return Field(field_id, rows, columns, nodes, tuple(edges), goals)


FIELDS = {"A3_3X4": _make("A3_3X4", 4), "A3_3X5": _make("A3_3X5", 5)}


def get_field(field_id: str) -> Field:
    try:
        return FIELDS[field_id]
    except KeyError:
        raise ValueError(f"Unsupported field_id: {field_id}") from None
