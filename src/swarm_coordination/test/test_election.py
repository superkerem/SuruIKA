from dataclasses import replace

import pytest
from swarm_common.types import EventKind, Formation, MissionPhase, Pose2D

from swarm_coordination.coordinator import (
    CoordinationEvent,
    CoordinationSettings,
    LeadershipNotice,
    SwarmCoordinator,
)
from swarm_coordination.election import AcknowledgeElection, RequestElection
from swarm_coordination.formation import FormationSettings
from swarm_coordination.membership import Member, MembershipTable, priority_score

SETTINGS = CoordinationSettings(
    heartbeat_timeout=2.0,
    reply_timeout=0.5,
    claim_timeout=1.5,
    battery_weight=0.4,
    distance_weight=0.6,
    max_distance=28.28,
)
FORMATION = FormationSettings(
    distance=1.0,
    angle_deg=35.0,
    column_corridor_width=1.2,
    column_release_width=1.4,
    column_hold_time=2.0,
    corridor_margin=0.2,
    adaptive_corridor_width=False,
)
TARGET = (9.0, 0.0)
HEARTBEAT_PERIOD = 0.5
TICK = 0.05


class Network:
    def __init__(self, robots):
        self.now = 0.0
        self.nodes = {i: SwarmCoordinator(i, SETTINGS, FORMATION) for i in robots}
        self.members = dict(robots)
        self.silent = set()
        self.muted_replies = set()
        self.events = []
        self.next_heartbeat = 0.0
        for node in self.nodes.values():
            node.set_target(TARGET)

    def own(self, robot_id):
        epoch = self.nodes[robot_id].election.epoch
        return replace(self.members[robot_id], epoch=epoch)

    def listeners(self, sender):
        return [n for i, n in self.nodes.items() if i != sender and i not in self.silent]

    def run(self, duration):
        end = self.now + duration
        while self.now < end - 1e-9:
            self.now += TICK
            if self.now >= self.next_heartbeat:
                self.next_heartbeat += HEARTBEAT_PERIOD
                self.exchange_heartbeats()
            for robot_id in self.active():
                node = self.nodes[robot_id]
                self.deliver(robot_id, node.tick(self.own(robot_id), True, 9.0, self.now))

    def active(self):
        return [i for i in self.nodes if i not in self.silent]

    def exchange_heartbeats(self):
        for sender in self.active():
            for receiver in self.active():
                if receiver != sender:
                    actions = self.nodes[receiver].on_heartbeat(self.own(sender), self.now)
                    self.deliver(receiver, actions)

    def deliver(self, sender, actions):
        for action in actions:
            if isinstance(action, CoordinationEvent):
                self.events.append((self.now, sender, action))
            elif isinstance(action, LeadershipNotice):
                for node in self.listeners(sender):
                    node.on_notice(sender, action, self.now)
            elif action.receiver_id not in self.silent:
                self.deliver_direct(sender, action)

    def deliver_direct(self, sender, action):
        receiver = self.nodes[action.receiver_id]
        if isinstance(action, RequestElection):
            if action.receiver_id in self.muted_replies:
                return
            node = self.nodes[sender]
            own = self.own(sender)
            member = replace(own, score=node.score(own.battery, own.pose))
            replies = receiver.on_request(
                self.own(action.receiver_id), member, node.election.epoch, self.now
            )
            self.deliver(action.receiver_id, replies)
        elif isinstance(action, AcknowledgeElection):
            receiver.on_acknowledge(sender, self.now)

    def leaders(self):
        return {self.nodes[i].election.leader_id for i in self.active()}

    def times_of(self, kind):
        return [time for time, _, event in self.events if event.kind is kind]


def robot(robot_id, x=0.0, battery=0.8, phase=MissionPhase.NAVIGATING):
    return Member(robot_id, Pose2D(x, 0.0), battery, phase)


def team(*members):
    return Network({member.robot_id: member for member in members})


def test_priority_score_formula():
    assert priority_score(0.5, 10.0, 20.0, 0.4, 0.6) == pytest.approx(0.4 * 0.5 - 0.6 * 0.5)


def test_highest_score_becomes_leader():
    network = team(robot(1, x=-5.0), robot(2, x=3.0), robot(3, x=-1.0))
    network.run(3.0)
    assert network.leaders() == {2}
    assert {node.election.epoch for node in network.nodes.values()} == {1}


def test_battery_decides_between_equal_distances():
    network = team(robot(1, battery=0.9), robot(2, battery=0.7), robot(3, battery=0.8))
    network.run(3.0)
    assert network.leaders() == {1}


def test_larger_id_wins_a_tie():
    network = team(robot(1), robot(2), robot(3))
    network.run(3.0)
    assert network.leaders() == {3}


def test_single_robot_elects_itself_after_objection_time():
    network = team(robot(4))
    network.run(0.45)
    assert network.leaders() == {0}
    network.run(0.3)
    assert network.leaders() == {4}


@pytest.mark.parametrize('phase_offset', [0.0, 0.1, 0.25, 0.4])
def test_lost_leader_is_replaced_within_deadlines(phase_offset):
    network = team(robot(1, x=5.0), robot(2, x=2.0), robot(3), robot(4, x=-2.0))
    network.run(3.0 + phase_offset)
    assert network.leaders() == {1}
    failure = network.now
    network.silent.add(1)
    network.run(5.0)
    assert network.leaders() == {2}
    assert max(network.times_of(EventKind.LEADER_LOST)) - failure <= 3.0
    assert network.times_of(EventKind.LEADER_ELECTED)[-1] - failure <= 5.0
    assert network.nodes[2].election.epoch == 2


def test_silent_leader_is_kept_before_timeout():
    network = team(robot(1, x=5.0), robot(2))
    network.run(3.0)
    network.silent.add(1)
    network.run(1.4)
    assert network.leaders() == {1}


def test_unresponsive_candidate_is_skipped():
    network = team(robot(1, x=5.0), robot(2, x=2.0), robot(3))
    network.exchange_heartbeats()
    network.silent.add(1)
    network.run(1.8)
    assert network.leaders() == {2}


def test_finished_leader_hands_over():
    network = team(robot(1, x=5.0), robot(2, x=2.0), robot(3))
    network.run(3.0)
    network.members[1] = robot(1, x=5.0, phase=MissionPhase.COMPLETED)
    network.run(2.0)
    assert network.nodes[2].election.leader_id == 2
    assert network.nodes[3].election.leader_id == 2
    assert network.times_of(EventKind.LEADER_LOST) == []


def test_higher_epoch_is_always_accepted():
    node = SwarmCoordinator(1, SETTINGS, FORMATION)
    node.on_notice(2, LeadershipNotice(3, 0.9, Formation.V, ()), 0.0)
    node.on_notice(3, LeadershipNotice(4, -0.9, Formation.V, ()), 0.1)
    node.on_notice(2, LeadershipNotice(3, 0.9, Formation.V, ()), 0.2)
    assert (node.election.leader_id, node.election.epoch) == (3, 4)


@pytest.mark.parametrize('order', [(2, 3), (3, 2)])
def test_same_epoch_keeps_the_stronger_leader(order):
    scores = {2: 0.1, 3: 0.4}
    node = SwarmCoordinator(1, SETTINGS, FORMATION)
    for leader_id in order:
        node.on_notice(leader_id, LeadershipNotice(1, scores[leader_id], Formation.V, ()), 0.0)
    assert node.election.leader_id == 3


def test_separated_groups_agree_after_reconnection():
    network = team(robot(1, x=5.0), robot(2, x=2.0))
    network.silent.add(2)
    network.run(2.0)
    network.silent = {1}
    network.run(3.0)
    network.silent = set()
    network.run(3.0)
    assert len(network.leaders()) == 1


def test_member_times_out_after_four_periods():
    table = MembershipTable(2.0)
    table.update(robot(1), 10.0)
    assert table.is_alive(1, 12.0)
    assert not table.is_alive(1, 12.1)


def test_only_leader_reports_election():
    network = team(robot(1), robot(2), robot(3))
    network.run(3.0)
    kind = EventKind.LEADER_ELECTED
    reports = [(s, e.subject_id) for _, s, e in network.events if e.kind is kind]
    assert reports == [(3, 3)]
