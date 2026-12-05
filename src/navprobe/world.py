"""Immutable current-world observations; no agent policies or future trajectories."""
from dataclasses import dataclass


@dataclass(frozen=True)
class DynamicObstacleState:
    id: str
    position: tuple[float, float, float]
    orientation: tuple[float, float, float, float]  # MuJoCo w,x,y,z
    velocity: tuple[float, float, float]
    radius: float
    height: float


@dataclass(frozen=True)
class SimulationObservation:
    time: float  # simulation seconds
    dynamic_obstacles: tuple[DynamicObstacleState, ...] = ()


class WorldView:
    """Latest snapshot only; runtime policies are owned separately by the worker."""
    def __init__(self):
        self._observation = SimulationObservation(0.)

    @property
    def observation(self):
        return self._observation

    def _publish(self, observation):
        self._observation = observation
