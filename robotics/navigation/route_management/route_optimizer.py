"""Route order optimization: nearest neighbour + 2-opt improvement."""
from __future__ import annotations

import numpy as np


def route_length(points, order):
    """Open-route length visiting ``order`` (no return to start)."""
    points = np.asarray(points, dtype=float)
    seq = points[list(order)]
    return float(np.sum(np.linalg.norm(np.diff(seq, axis=0), axis=1)))


def nearest_neighbor_order(points, start_index=0):
    """Greedy nearest-neighbour visiting order (open route)."""
    points = np.asarray(points, dtype=float)
    n = len(points)
    unvisited = set(range(n))
    current = start_index
    unvisited.remove(current)
    order = [current]
    while unvisited:
        nearest = min(unvisited,
                      key=lambda i: float(np.linalg.norm(
                          points[i] - points[current])))
        order.append(nearest)
        unvisited.remove(nearest)
        current = nearest
    return order


def two_opt(order, points, max_iterations=100):
    """2-opt local search on an open route; returns (order, length)."""
    order = list(order)
    best = route_length(points, order)
    improved = True
    iterations = 0
    while improved and iterations < max_iterations:
        improved = False
        iterations += 1
        for i in range(1, len(order) - 1):
            for j in range(i + 1, len(order)):
                candidate = order[:i] + order[i:j + 1][::-1] + order[j + 1:]
                length = route_length(points, candidate)
                if length < best - 1e-12:
                    order, best = candidate, length
                    improved = True
    return order, best


def optimize_route(points, start_index=0):
    """NN seeding + 2-opt; returns (order, length_before, length_after)."""
    order = nearest_neighbor_order(points, start_index)
    before = route_length(points, order)
    order, after = two_opt(order, points)
    return order, before, after
