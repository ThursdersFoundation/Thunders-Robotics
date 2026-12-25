"""Frame tree: named coordinate frames with lookup between any two frames."""
from __future__ import annotations

import numpy as np

from robotics.kinematics.transformations.homogeneous_transform import (
    apply,
    apply_to_pose,
    inverse,
)


class FrameTree:
    """A minimal transform tree (like a tiny tf2).

    Frames are stored with their transform relative to the parent; lookups
    walk up both branches to the root and compose.

    Example::

        tree = FrameTree()
        tree.add_frame("base_link", "odom", T_odom_base)
        tree.add_frame("lidar", "base_link", T_base_lidar)
        point_odom = tree.transform_point("lidar", "odom", [0.1, 0.0, 0.0])
    """

    def __init__(self, root="world"):
        self.root = root
        self._parent = {root: None}
        self._t_parent_child = {root: np.eye(4)}

    def add_frame(self, name, parent, T_parent_frame=None):
        """Register a new frame; raises KeyError on unknown parent/duplicate."""
        if name in self._parent:
            raise KeyError(f"frame '{name}' already exists")
        if parent not in self._parent:
            raise KeyError(f"parent frame '{parent}' unknown")
        T = np.eye(4) if T_parent_frame is None else np.asarray(T_parent_frame, float)
        self._parent[name] = parent
        self._t_parent_child[name] = T
        return self

    def set_transform(self, name, T_parent_frame):
        """Update an existing frame's parent-relative transform."""
        if name not in self._parent:
            raise KeyError(f"frame '{name}' unknown")
        self._t_parent_child[name] = np.asarray(T_parent_frame, dtype=float)

    def _chain_to_root(self, name):
        chain = []
        node = name
        while node is not None:
            chain.append(node)
            node = self._parent[node]
        return chain

    def lookup(self, from_frame, to_frame):
        """Transform mapping coordinates in ``from_frame`` to ``to_frame``."""
        if from_frame not in self._parent or to_frame not in self._parent:
            raise KeyError("unknown frame in lookup")
        up = self._chain_to_root(from_frame)     # from_frame ... root
        down = self._chain_to_root(to_frame)     # to_frame ... root
        common = None
        for f in up:
            if f in down:
                common = f
                break
        if common is None:
            raise ValueError("frames do not share a common root")
        # T_{from->common}: compose parent edges walking up from from_frame
        T_from_common = np.eye(4)
        for f in up[: up.index(common)]:
            T_from_common = self._t_parent_child[f] @ T_from_common
        # T_{to->common} built the same way, then inverted
        T_to_common = np.eye(4)
        for f in down[: down.index(common)]:
            T_to_common = self._t_parent_child[f] @ T_to_common
        # T_{from->to} = T_{common->to} @ T_{from->common}
        return inverse(T_to_common) @ T_from_common

    def transform_point(self, from_frame, to_frame, point):
        """Express a 3D point given in ``from_frame`` inside ``to_frame``."""
        return apply(self.lookup(from_frame, to_frame), point)

    def transform_pose(self, from_frame, to_frame, T_pose_in_from):
        """Express a 4x4 pose given in ``from_frame`` inside ``to_frame``."""
        return apply_to_pose(self.lookup(from_frame, to_frame), T_pose_in_from)

    def frames(self):
        """All registered frame names."""
        return list(self._parent.keys())
