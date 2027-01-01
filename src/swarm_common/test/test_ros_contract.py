import pytest
from swarm_common.angles import yaw_from_quaternion
from swarm_common.node import find_topic, load_contract, message_from_pose
from swarm_common.types import EventKind, Formation, MissionPhase, Pose2D, ReplanTrigger
from swarm_interfaces.msg import LeaderAnnouncement, MissionState, SwarmEvent


@pytest.mark.parametrize(
    ('mirror', 'message_type', 'prefix'),
    [
        (MissionPhase, MissionState, ''),
        (EventKind, SwarmEvent, ''),
        (ReplanTrigger, SwarmEvent, 'TRIGGER_'),
        (Formation, LeaderAnnouncement, 'FORMATION_'),
    ],
)
def test_enums_match_message_constants(mirror, message_type, prefix):
    for member in mirror:
        assert getattr(message_type, f'{prefix}{member.name}') == member.value


def test_internal_topics_are_resolved_from_contract():
    assert find_topic('mission_state')['type'] == 'swarm_interfaces/msg/MissionState'
    assert find_topic('/swarm/leader')['durability'] == 'transient_local'
    assert set(load_contract()) == {'shared_topics', 'robot_topics', 'internal_topics'}


@pytest.mark.parametrize('yaw', [-3.0, -0.5, 0.0, 1.2, 3.1])
def test_yaw_survives_message_conversion(yaw):
    pose = message_from_pose(Pose2D(1.0, 2.0, yaw))
    assert yaw_from_quaternion(pose.orientation) == pytest.approx(yaw)
