import math
from dataclasses import dataclass

from swarm_common.types import Pose2D


@dataclass(frozen=True)
class Station:
    x: float
    y: float
    normal: float
    width: float
    slot_spacing: float
    occupied_ratio: float

    @property
    def slot_count(self):
        return max(1, math.floor(self.width / self.slot_spacing + 1e-9))

    def slot_offsets(self):
        centre = (self.slot_count - 1) / 2.0
        return [(index - centre) * self.slot_spacing for index in range(self.slot_count)]

    def lateral_offset(self, point):
        return -math.sin(self.normal) * (point[0] - self.x) + math.cos(self.normal) * (
            point[1] - self.y
        )

    def contact_pose(self, offset):
        return Pose2D(
            self.x - math.sin(self.normal) * offset,
            self.y + math.cos(self.normal) * offset,
            math.remainder(self.normal + math.pi, math.tau),
        )

    def standoff_point(self, offset, distance):
        contact = self.contact_pose(offset)
        return (
            contact.x + math.cos(self.normal) * distance,
            contact.y + math.sin(self.normal) * distance,
        )

    def assign_slot(self, robot_id, participants, taken_points):
        offsets = {i: self.lateral_offset(point) for i, point in participants.items()}
        queue = sorted(offsets, key=lambda i: (offsets[i], i))
        slots = self._free_slots(taken_points)
        if len(queue) > len(slots):
            return min(slots, key=lambda slot: (abs(slot - offsets[robot_id]), slot))
        wanted = [offsets[i] for i in queue]
        return self._match_in_order(wanted, slots)[queue.index(robot_id)]

    def is_taken(self, slot, points):
        clearance = self.slot_spacing * self.occupied_ratio
        return any(abs(slot - self.lateral_offset(point)) < clearance for point in points)

    def _free_slots(self, taken_points):
        free = [slot for slot in self.slot_offsets() if not self.is_taken(slot, taken_points)]
        return free or self.slot_offsets()

    def _match_in_order(self, wanted, slots):
        best = {0: (0.0, ())}
        for slot in slots:
            following = dict(best)
            for count, (cost, chosen) in best.items():
                if count == len(wanted):
                    continue
                candidate = cost + (slot - wanted[count]) ** 2, (*chosen, slot)
                if count + 1 not in following or candidate < following[count + 1]:
                    following[count + 1] = candidate
            best = following
        return best[len(wanted)][1]
