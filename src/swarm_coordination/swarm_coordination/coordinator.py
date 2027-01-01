import math
from dataclasses import dataclass, field, replace

from swarm_common.types import EventKind, Formation, MissionPhase

from swarm_coordination.election import ClaimLeadership, LeaderElection
from swarm_coordination.formation import FormationSelector, assign_slots, close_gaps
from swarm_coordination.membership import (
    CANDIDATE_PHASES,
    FINISHED_PHASES,
    MembershipTable,
    priority_score,
)

FOLLOWER_PHASES = CANDIDATE_PHASES - {MissionPhase.IDLE}


@dataclass(frozen=True)
class CoordinationSettings:
    heartbeat_timeout: float
    reply_timeout: float
    claim_timeout: float
    battery_weight: float
    distance_weight: float
    max_distance: float


@dataclass(frozen=True)
class LeadershipNotice:
    epoch: int
    score: float
    formation: Formation
    order: tuple


@dataclass(frozen=True)
class CoordinationEvent:
    kind: EventKind
    subject_id: int
    epoch: int
    duration: float = 0.0
    detail: str = ''


@dataclass
class LeadershipView:
    formation: Formation = Formation.V
    order: list = field(default_factory=list)


class SwarmCoordinator:
    def __init__(self, robot_id, settings, formation_settings):
        self._robot_id = robot_id
        self._settings = settings
        self._formation_settings = formation_settings
        self._selector = FormationSelector(formation_settings)
        self._vacancy_since = None
        self._target = None
        self.members = MembershipTable(settings.heartbeat_timeout)
        self.election = LeaderElection(robot_id, settings.reply_timeout, settings.claim_timeout)
        self.view = LeadershipView()

    @property
    def is_leader(self):
        return self.election.is_leader

    def reset(self):
        self.election.reset()
        self.members.clear()
        self.view = LeadershipView()
        self._selector.reset()
        self._vacancy_since = None
        self._target = None

    def set_target(self, target):
        self._target = target

    def score(self, battery, pose):
        settings = self._settings
        distance = math.dist(pose.point, self._target) if self._target else 0.0
        return priority_score(
            battery,
            distance,
            settings.max_distance,
            settings.battery_weight,
            settings.distance_weight,
        )

    def own_slot(self):
        if self._robot_id not in self.view.order:
            return None
        return self.view.order.index(self._robot_id)

    def on_heartbeat(self, member, now):
        self.members.update(member, now)
        outdated = member.epoch < self.election.epoch
        if self.is_leader and outdated and not self.election.is_running:
            return [self._notice()]
        return []

    def on_request(self, own, sender, epoch, now):
        self.members.update(own, now)
        self._note_vacancy(now)
        candidates = self._candidates(now)
        return self._translate(self.election.on_request(sender, epoch, now, candidates), now)

    def on_acknowledge(self, sender_id, now):
        self.election.on_acknowledge(sender_id, now)

    def on_notice(self, leader_id, notice, now):
        if leader_id == self._robot_id:
            return []
        if not self.election.on_claim(leader_id, notice.epoch, notice.score):
            return [self._notice()] if self.is_leader else []
        self.members.expect(leader_id, now)
        self.view = LeadershipView(notice.formation, list(notice.order))
        self._vacancy_since = None
        return []

    def tick(self, own, mission_active, corridor, now):
        self.members.update(own, now)
        actions = self._check_leader(now)
        if not mission_active or own.phase not in CANDIDATE_PHASES:
            self.election.cancel()
            return actions
        if self.election.leader_id == 0 and not self.election.is_running:
            self._note_vacancy(now)
            actions += self._translate(
                self.election.start(now, self._candidates(now)), now
            )
        actions += self._translate(self.election.tick(now, self._candidates(now)), now)
        if self.is_leader:
            actions += self._maintain_formation(corridor, now)
        return actions

    def _check_leader(self, now):
        leader_id = self.election.leader_id
        if leader_id == 0:
            return []
        silence = self.members.silence(leader_id, now)
        if silence > self._settings.heartbeat_timeout:
            self._declare_vacancy(now)
            return [
                CoordinationEvent(EventKind.LEADER_LOST, leader_id, self.election.epoch, silence)
            ]
        leader = self.members.get(leader_id)
        if leader is not None and leader.phase in FINISHED_PHASES:
            self._declare_vacancy(now)
        return []

    def _candidates(self, now):
        return [
            replace(member, score=self.score(member.battery, member.pose))
            for member in self.members.candidates(now)
        ]

    def _note_vacancy(self, now):
        if self.election.leader_id == 0 and self._vacancy_since is None:
            self._vacancy_since = now

    def _declare_vacancy(self, now):
        self.election.forget_leader()
        self.view = LeadershipView()
        self._vacancy_since = now

    def _translate(self, actions, now):
        translated = []
        for action in actions:
            if not isinstance(action, ClaimLeadership):
                translated.append(action)
                continue
            if self._vacancy_since is not None:
                translated.append(self._begin_leadership(now))
            translated.append(self._notice())
        return translated

    def _begin_leadership(self, now):
        duration = now - self._vacancy_since
        self._vacancy_since = None
        self._selector.reset()
        followers = self._followers(now)
        leader = self.members.get(self._robot_id)
        order = assign_slots(leader.pose, followers, Formation.V, self._formation_settings)
        self.view = LeadershipView(Formation.V, order)
        return CoordinationEvent(
            EventKind.LEADER_ELECTED, self._robot_id, self.election.epoch, duration
        )

    def _followers(self, now):
        return [
            member
            for member in self.members.alive(now)
            if member.robot_id != self._robot_id and member.phase in FOLLOWER_PHASES
        ]

    def _maintain_formation(self, corridor, now):
        active = {member.robot_id for member in self._followers(now)}
        order = close_gaps(self.view.order, active)
        switched = self._selector.update(corridor, len(order), now)
        if order == self.view.order and not switched:
            return []
        self.view = LeadershipView(self._selector.formation, order)
        event = CoordinationEvent(
            EventKind.FORMATION_CHANGED,
            self._robot_id,
            self.election.epoch,
            detail=f'{self.view.formation.name}:{",".join(map(str, order))}',
        )
        return [event, self._notice()]

    def _notice(self):
        return LeadershipNotice(
            self.election.epoch,
            self.election.leader_score,
            self.view.formation,
            tuple(self.view.order),
        )
