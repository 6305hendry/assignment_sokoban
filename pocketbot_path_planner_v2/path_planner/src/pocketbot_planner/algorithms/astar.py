"""A* backend. Uses a zero heuristic until a safe field-specific heuristic exists."""
from .search import astar

__all__ = ["astar"]
