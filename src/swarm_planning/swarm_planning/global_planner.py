from abc import ABC, abstractmethod
from dataclasses import dataclass


@dataclass(frozen=True)
class Route:
    indices: tuple
    cost: int
    expansions: int


class GlobalPlanner(ABC):
    def __init__(self, grid, goal):
        self.grid = grid
        self.goal = goal

    @abstractmethod
    def notify_changes(self, indices):
        raise NotImplementedError

    @abstractmethod
    def search(self, start):
        raise NotImplementedError
