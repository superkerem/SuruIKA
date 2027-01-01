import pytest
from rclpy.serialization import deserialize_message, serialize_message
from swarm_interfaces.msg import (
    ElectionMessage,
    GridCell,
    Heartbeat,
    LeaderAnnouncement,
    MapUpdate,
    MissionState,
    MissionStatus,
    MissionTarget,
    SwarmEvent,
)
from swarm_interfaces.srv import StartMission

EXPECTED_FIELDS = {
    ElectionMessage: {
        'stamp': 'builtin_interfaces/Time',
        'type': 'uint8',
        'sender_id': 'uint8',
        'receiver_id': 'uint8',
        'epoch': 'uint32',
        'priority_score': 'float',
    },
    GridCell: {
        'x': 'int32',
        'y': 'int32',
        'log_odds': 'float',
    },
    Heartbeat: {
        'stamp': 'builtin_interfaces/Time',
        'robot_id': 'uint8',
        'epoch': 'uint32',
        'leader_id': 'uint8',
        'pose': 'geometry_msgs/Pose',
        'battery': 'float',
        'priority_score': 'float',
        'state': 'swarm_interfaces/MissionState',
    },
    LeaderAnnouncement: {
        'stamp': 'builtin_interfaces/Time',
        'leader_id': 'uint8',
        'epoch': 'uint32',
        'priority_score': 'float',
        'formation': 'uint8',
        'formation_order': 'sequence<uint8>',
    },
    MapUpdate: {
        'header': 'std_msgs/Header',
        'robot_id': 'uint8',
        'source': 'uint8',
        'resolution': 'float',
        'cells': 'sequence<swarm_interfaces/GridCell>',
    },
    MissionState: {
        'value': 'uint8',
    },
    MissionStatus: {
        'stamp': 'builtin_interfaces/Time',
        'mission_id': 'uint32',
        'phase': 'swarm_interfaces/MissionState',
        'leader_id': 'uint8',
        'epoch': 'uint32',
        'total_robots': 'uint8',
        'completed_robots': 'uint8',
        'remaining_robots': 'uint8',
        'inactive_robots': 'uint8',
        'robots': 'sequence<swarm_interfaces/Heartbeat>',
    },
    MissionTarget: {
        'header': 'std_msgs/Header',
        'mission_id': 'uint32',
        'position': 'geometry_msgs/Point',
        'approach_distance': 'double',
        'algorithm': 'string',
    },
    SwarmEvent: {
        'stamp': 'builtin_interfaces/Time',
        'type': 'uint8',
        'trigger': 'uint8',
        'reporter_id': 'uint8',
        'subject_id': 'uint8',
        'epoch': 'uint32',
        'algorithm': 'string',
        'duration_ms': 'double',
        'detail': 'string',
    },
}

EXPECTED_STATES = [
    'IDLE',
    'LEADER_ELECTION',
    'NAVIGATING',
    'REPLANNING',
    'FINAL_APPROACH',
    'COMPLETED',
    'EMERGENCY_STOP',
    'INACTIVE',
]

EXPECTED_EVENTS = [
    'LEADER_LOST',
    'LEADER_ELECTED',
    'PATH_PLANNED',
    'REPLANNED',
    'PLANNING_FAILED',
    'ARRIVAL_CONFIRMED',
    'NODE_FAILED',
    'NODE_EXITED',
    'ROBOT_INACTIVE',
    'EMERGENCY_STOP_ENGAGED',
    'EMERGENCY_STOP_RELEASED',
    'LOCAL_MINIMUM',
    'COLLISION',
    'FORMATION_CHANGED',
]

EXPECTED_TRIGGERS = [
    'TRIGGER_NONE',
    'TRIGGER_NEW_OBSTACLE',
    'TRIGGER_PATH_DEVIATION',
    'TRIGGER_NEW_LEADER',
    'TRIGGER_LOCAL_MINIMUM',
]


@pytest.mark.parametrize('message_type', EXPECTED_FIELDS, ids=lambda t: t.__name__)
def test_fields_are_frozen(message_type):
    actual = {
        name: 'float' if kind == 'float32' else kind
        for name, kind in message_type.get_fields_and_field_types().items()
    }
    assert actual == EXPECTED_FIELDS[message_type]


@pytest.mark.parametrize(
    ('message_type', 'names'),
    [
        (MissionState, EXPECTED_STATES),
        (SwarmEvent, EXPECTED_EVENTS),
        (SwarmEvent, EXPECTED_TRIGGERS),
        (ElectionMessage, ['ELECTION', 'OK']),
        (LeaderAnnouncement, ['FORMATION_V', 'FORMATION_COLUMN']),
        (MapUpdate, ['SOURCE_SENSOR', 'SOURCE_LOCAL_MINIMUM']),
    ],
)
def test_constant_values_are_frozen(message_type, names):
    assert [getattr(message_type, name) for name in names] == list(range(len(names)))


def test_start_service_is_frozen():
    assert StartMission.Request.get_fields_and_field_types() == {
        'position': 'geometry_msgs/Point',
        'algorithm': 'string',
    }
    assert StartMission.Response.get_fields_and_field_types() == {
        'accepted': 'boolean',
        'message': 'string',
    }


def test_algorithm_names():
    assert MissionTarget.ALGORITHM_ASTAR == 'astar'
    assert MissionTarget.ALGORITHM_DSTAR_LITE == 'dstar_lite'


def test_populated_messages_survive_serialization():
    heartbeat = Heartbeat(robot_id=3, epoch=7, leader_id=5, battery=0.75, priority_score=-0.25)
    heartbeat.pose.position.x = 4.5
    heartbeat.state.value = MissionState.NAVIGATING
    status = MissionStatus(mission_id=2, total_robots=3, remaining_robots=3, robots=[heartbeat])
    leader = LeaderAnnouncement(
        leader_id=5,
        epoch=7,
        formation=LeaderAnnouncement.FORMATION_COLUMN,
        formation_order=[5, 3, 1],
    )
    update = MapUpdate(robot_id=3, cells=[GridCell(x=-12, y=40, log_odds=1.5)])
    for message in (heartbeat, status, leader, update):
        assert deserialize_message(serialize_message(message), type(message)) == message
