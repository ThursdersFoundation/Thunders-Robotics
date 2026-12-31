"""Navigation state machine.

Formalizes the mission lifecycle: IDLE -> PLANNING -> FOLLOWING ->
GOAL_REACHED, with AVOIDING / RECOVERING / PAUSED / ERROR detours.
Illegal transitions raise :class:`InvalidTransition`, so bugs surface
immediately instead of producing undefined robot behaviour.

Part of the Thunders Robotics autonomous stack.
"""
from __future__ import annotations

import time
from enum import Enum, auto
from typing import Callable, Dict, Optional, Set


class NavigationState(Enum):
    IDLE = auto()          # no active goal
    PLANNING = auto()      # (re)planning a path to the goal
    FOLLOWING = auto()     # tracking the current path
    AVOIDING = auto()      # local avoidance has taken over
    RECOVERING = auto()    # executing a recovery behaviour
    PAUSED = auto()        # mission parked by the operator
    GOAL_REACHED = auto()  # mission complete
    ERROR = auto()         # unrecoverable failure this mission


class InvalidTransition(Exception):
    """Raised when a transition is not allowed from the current state."""


class NavigationStateMachine:
    """State + transition guards + per-state timers."""

    ALLOWED: Dict[NavigationState, Set[NavigationState]] = {
        NavigationState.IDLE: {NavigationState.PLANNING, NavigationState.PAUSED},
        NavigationState.PLANNING: {NavigationState.FOLLOWING,
                                   NavigationState.RECOVERING,
                                   NavigationState.GOAL_REACHED,
                                   NavigationState.ERROR,
                                   NavigationState.IDLE},
        NavigationState.FOLLOWING: {NavigationState.AVOIDING,
                                    NavigationState.PLANNING,
                                    NavigationState.RECOVERING,
                                    NavigationState.GOAL_REACHED,
                                    NavigationState.PAUSED,
                                    NavigationState.ERROR,
                                    NavigationState.IDLE},
        NavigationState.AVOIDING: {NavigationState.FOLLOWING,
                                   NavigationState.PLANNING,
                                   NavigationState.RECOVERING,
                                   NavigationState.GOAL_REACHED,
                                   NavigationState.ERROR,
                                   NavigationState.IDLE},
        NavigationState.RECOVERING: {NavigationState.PLANNING,
                                     NavigationState.ERROR,
                                     NavigationState.IDLE},
        NavigationState.PAUSED: {NavigationState.FOLLOWING,
                                 NavigationState.PLANNING,
                                 NavigationState.IDLE},
        NavigationState.GOAL_REACHED: {NavigationState.IDLE,
                                       NavigationState.PLANNING},
        NavigationState.ERROR: {NavigationState.IDLE,
                                NavigationState.PLANNING},
    }

    def __init__(self, initial: NavigationState = NavigationState.IDLE,
                 on_enter: Optional[Callable[[NavigationState], None]] = None):
        self.state = initial
        self._state_entered_at = time.monotonic()
        self._on_enter = on_enter
        self.transition_count = 0

    # ------------------------------------------------------------------ #
    @property
    def time_in_state(self) -> float:
        return time.monotonic() - self._state_entered_at

    def can_transition(self, target: NavigationState) -> bool:
        return target in self.ALLOWED.get(self.state, set()) \
            or target is self.state

    def transition_to(self, target: NavigationState) -> NavigationState:
        """Move to ``target``; raises on illegal jumps (self-loops allowed)."""
        if target is self.state:
            return self.state
        if not self.can_transition(target):
            raise InvalidTransition(
                f"illegal transition {self.state.name} -> {target.name}")
        self.state = target
        self._state_entered_at = time.monotonic()
        self.transition_count += 1
        if self._on_enter is not None:
            self._on_enter(target)
        return self.state

    def try_transition(self, target: NavigationState) -> bool:
        """Non-raising variant; returns whether the transition happened."""
        if self.can_transition(target):
            self.transition_to(target)
            return True
        return False

    # ------------------------------------------------------------------ #
    # Convenience predicates
    # ------------------------------------------------------------------ #
    @property
    def is_active(self) -> bool:
        return self.state not in (NavigationState.IDLE,
                                  NavigationState.PAUSED,
                                  NavigationState.GOAL_REACHED,
                                  NavigationState.ERROR)

    @property
    def is_mission_complete(self) -> bool:
        return self.state is NavigationState.GOAL_REACHED

    def reset(self) -> None:
        self.state = NavigationState.IDLE
        self._state_entered_at = time.monotonic()
        self.transition_count = 0
