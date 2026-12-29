"""RRT*: optimal RRT with choose-parent and rewiring."""
from __future__ import annotations

import numpy as np

from robotics.navigation.path_planning.rrt import (
    _Node,
    _trace,
    point_collides,
    segment_collides,
)


def rrt_star_plan(start, goal, obstacles, bounds, step=0.3, max_iter=3000,
                  goal_bias=0.05, tolerance=0.2, margin=0.05,
                  neighbor_radius=0.8, rng=None, seed=None):
    """Asymptotically optimal RRT; returns waypoints or None.

    Costs accumulate along the tree; new nodes pick the cheapest collision-
    free parent inside ``neighbor_radius`` and existing neighbours are
    rewired through the new node when that shortens them.
    """
    rng = rng if rng is not None else np.random.default_rng(seed)
    if point_collides(start, obstacles, margin) or \
            point_collides(goal, obstacles, margin):
        raise ValueError("start or goal is inside an obstacle")
    nodes = [_Node(start)]
    costs = [0.0]

    def cost_of(node):
        return costs[nodes.index(node)]

    best_goal = None
    for _ in range(max_iter):
        if rng.random() < goal_bias:
            target = np.asarray(goal, dtype=float)
        else:
            target = np.array([rng.uniform(bounds[0], bounds[2]),
                               rng.uniform(bounds[1], bounds[3])])
        nearest = min(nodes, key=lambda n: float(np.linalg.norm(n.pos - target)))
        direction = target - nearest.pos
        norm = np.linalg.norm(direction)
        if norm < 1e-9:
            continue
        new_pos = nearest.pos + direction / norm * min(step, norm)
        if point_collides(new_pos, obstacles, margin):
            continue
        if segment_collides(nearest.pos, new_pos, obstacles, margin):
            continue
        # choose parent: cheapest collision-free neighbour
        neighbours = [n for n in nodes
                      if float(np.linalg.norm(n.pos - new_pos)) <= neighbor_radius
                      and not segment_collides(n.pos, new_pos, obstacles, margin)]
        parent = nearest
        base_cost = costs[nodes.index(nearest)] + norm
        for n in neighbours:
            c = costs[nodes.index(n)] + float(np.linalg.norm(n.pos - new_pos))
            if c < base_cost:
                parent, base_cost = n, c
        node = _Node(new_pos, parent)
        nodes.append(node)
        costs.append(base_cost)
        # rewire neighbours through the new node
        for n in neighbours:
            if n is parent:
                continue
            new_cost = base_cost + float(np.linalg.norm(n.pos - new_pos))
            if new_cost < costs[nodes.index(n)] and not segment_collides(
                    new_pos, n.pos, obstacles, margin):
                n.parent = node
                costs[nodes.index(n)] = new_cost
        if np.linalg.norm(new_pos - np.asarray(goal)) <= tolerance and \
                not segment_collides(new_pos, np.asarray(goal), obstacles, margin):
            candidate_cost = base_cost + float(np.linalg.norm(
                new_pos - np.asarray(goal)))
            if best_goal is None or candidate_cost < best_goal[0]:
                goal_node = _Node(goal, node)
                best_goal = (candidate_cost, goal_node)
    if best_goal is None:
        return None
    return _trace(best_goal[1])
