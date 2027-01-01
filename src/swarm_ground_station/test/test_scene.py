from swarm_common.types import MissionPhase
from swarm_ground_station.scene import OCCUPIED, SharedMapImage, describe_robot


def test_every_phase_has_an_appearance():
    labels = {describe_robot(1, phase, False).label for phase in MissionPhase}
    assert len(labels) == len(MissionPhase)


def test_leader_is_labelled():
    assert 'lider' in describe_robot(2, MissionPhase.NAVIGATING, True).label
    assert 'lider' not in describe_robot(2, MissionPhase.NAVIGATING, False).label


def test_cells_are_drawn_at_their_position():
    image = SharedMapImage(6.0, 0.1)
    image.changed = False
    image.add([(-30, -30), (29, 29), (30, 0), (0, -31)])
    assert image.width == 60
    assert image.cells[0] == image.cells[-1] == OCCUPIED
    assert sum(image.cells) == 2 * OCCUPIED
    assert image.changed


def test_clearing_removes_obstacles():
    image = SharedMapImage(6.0, 0.1)
    image.add([(0, 0)])
    image.clear()
    assert sum(image.cells) == 0
    assert image.changed
