"""Route manager - named, reusable waypoint routes.

Stores whole routes (ordered waypoint lists) by name so missions can be
re-run or swapped from config files: ``add_route("patrol", [...])``,
``start_route("patrol")``.  Routes round-trip through plain dicts for
YAML persistence.

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

from ..localization.pose_estimator import Point2D
from .waypoint_manager import Waypoint, WaypointManager


@dataclass
class Route:
    """A named, ordered sequence of waypoints."""
    name: str
    waypoints: List[Waypoint] = field(default_factory=list)
    loop: bool = False

    def to_dict(self) -> Dict:
        return {
            "name": self.name,
            "loop": self.loop,
            "waypoints": [
                {"x": w.position.x, "y": w.position.y, "yaw": w.yaw,
                 "tolerance": w.tolerance, "name": w.name}
                for w in self.waypoints
            ],
        }

    @classmethod
    def from_dict(cls, data: Dict) -> "Route":
        waypoints: List[Waypoint] = []
        for w in data.get("waypoints", []):
            waypoints.append(Waypoint(
                position=Point2D(float(w.get("x", 0.0)),
                                 float(w.get("y", 0.0))),
                yaw=float(w["yaw"]) if w.get("yaw") is not None else None,
                tolerance=float(w.get("tolerance", 0.15)),
                name=str(w.get("name", ""))))
        return cls(name=str(data.get("name", "route")),
                   waypoints=waypoints,
                   loop=bool(data.get("loop", False)))


class RouteManager:
    """Registry of named routes with an active-route runner."""

    def __init__(self):
        self._routes: Dict[str, Route] = {}
        self._active: Optional[str] = None
        self._runner: Optional[WaypointManager] = None

    # ------------------------------------------------------------------ #
    # Registry
    # ------------------------------------------------------------------ #
    def add_route(self, name: str, waypoints: List[Waypoint],
                  loop: bool = False) -> Route:
        route = Route(name=name, waypoints=list(waypoints), loop=loop)
        self._routes[name] = route
        return route

    def remove_route(self, name: str) -> bool:
        if name not in self._routes:
            return False
        if self._active == name:
            self._active = None
            self._runner = None
        del self._routes[name]
        return True

    @property
    def route_names(self) -> List[str]:
        return sorted(self._routes.keys())

    def get_route(self, name: str) -> Optional[Route]:
        return self._routes.get(name)

    def has_route(self, name: str) -> bool:
        return name in self._routes

    # ------------------------------------------------------------------ #
    # Active route
    # ------------------------------------------------------------------ #
    def start_route(self, name: str) -> bool:
        route = self._routes.get(name)
        if route is None:
            return False
        runner = WaypointManager(loop=route.loop)
        for waypoint in route.waypoints:
            runner.add(waypoint)
        self._runner = runner
        self._active = name
        return True

    @property
    def active_route(self) -> Optional[str]:
        return self._active

    @property
    def runner(self) -> Optional[WaypointManager]:
        return self._runner

    @property
    def current_waypoint(self) -> Optional[Waypoint]:
        return self._runner.current if self._runner is not None else None

    def update(self, pose) -> list:
        """Advance the active route; returns waypoint events."""
        if self._runner is None:
            return []
        return self._runner.update(pose)

    @property
    def finished(self) -> bool:
        return self._runner is None or self._runner.reached_all

    def stop(self) -> None:
        self._active = None
        self._runner = None

    # ------------------------------------------------------------------ #
    # Persistence
    # ------------------------------------------------------------------ #
    def to_dict(self) -> Dict:
        return {name: route.to_dict() for name, route in self._routes.items()}

    @classmethod
    def from_dict(cls, data: Dict) -> "RouteManager":
        manager = cls()
        for name, route_data in data.items():
            route_data = dict(route_data)
            route_data.setdefault("name", name)
            manager._routes[name] = Route.from_dict(route_data)
        return manager
