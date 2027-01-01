from dataclasses import dataclass

from swarm_common.types import MissionPhase

PHASE_LABELS = {
    MissionPhase.IDLE: 'bekliyor',
    MissionPhase.LEADER_ELECTION: 'lider seçiyor',
    MissionPhase.NAVIGATING: 'ilerliyor',
    MissionPhase.REPLANNING: 'rota yeniliyor',
    MissionPhase.FINAL_APPROACH: 'yanaşıyor',
    MissionPhase.COMPLETED: 'tamamladı',
    MissionPhase.EMERGENCY_STOP: 'durduruldu',
    MissionPhase.INACTIVE: 'pasif',
}
PHASE_COLOURS = {
    MissionPhase.IDLE: (0.55, 0.55, 0.55),
    MissionPhase.LEADER_ELECTION: (0.60, 0.35, 0.75),
    MissionPhase.NAVIGATING: (0.13, 0.37, 0.70),
    MissionPhase.REPLANNING: (0.13, 0.37, 0.70),
    MissionPhase.FINAL_APPROACH: (0.00, 0.60, 0.65),
    MissionPhase.COMPLETED: (0.10, 0.60, 0.25),
    MissionPhase.EMERGENCY_STOP: (0.85, 0.15, 0.15),
    MissionPhase.INACTIVE: (0.25, 0.25, 0.25),
}
TRAVEL_PHASES = frozenset({MissionPhase.NAVIGATING, MissionPhase.REPLANNING})
OCCUPIED = 100
FREE = 0


@dataclass(frozen=True)
class RobotAppearance:
    label: str
    colour: tuple


def describe_robot(robot_id, phase, is_leader):
    status = 'lider' if is_leader else PHASE_LABELS[phase]
    if is_leader and phase not in TRAVEL_PHASES:
        status = f'lider\n{PHASE_LABELS[phase]}'
    return RobotAppearance(f'{robot_id}\n{status}', PHASE_COLOURS[phase])


class SharedMapImage:
    def __init__(self, arena_size, resolution):
        self._half_count = round(arena_size / resolution / 2.0)
        self.resolution = resolution
        self.width = 2 * self._half_count
        self.origin = -self._half_count * resolution
        self.clear()

    def clear(self):
        self.cells = [FREE] * (self.width * self.width)
        self.changed = True

    def add(self, cells):
        for x, y in cells:
            column, row = x + self._half_count, y + self._half_count
            if 0 <= column < self.width and 0 <= row < self.width:
                self.cells[row * self.width + column] = OCCUPIED
                self.changed = True
