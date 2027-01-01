from dataclasses import dataclass
from enum import Enum, auto


@dataclass(frozen=True)
class RequestElection:
    receiver_id: int


@dataclass(frozen=True)
class AcknowledgeElection:
    receiver_id: int


@dataclass(frozen=True)
class ClaimLeadership:
    epoch: int


class ElectionPhase(Enum):
    SETTLED = auto()
    AWAITING_OBJECTION = auto()
    AWAITING_REPLY = auto()
    AWAITING_CLAIM = auto()


class LeaderElection:
    def __init__(self, robot_id, reply_timeout, claim_timeout):
        self._robot_id = robot_id
        self._reply_timeout = reply_timeout
        self._claim_timeout = claim_timeout
        self._excluded = set()
        self._candidate_id = 0
        self._deadline = 0.0
        self._highest_epoch = 0
        self.phase = ElectionPhase.SETTLED
        self.leader_id = 0
        self.leader_score = 0.0
        self.epoch = 0

    @property
    def is_leader(self):
        return self.leader_id == self._robot_id

    @property
    def is_running(self):
        return self.phase is not ElectionPhase.SETTLED

    def forget_leader(self):
        self.leader_id = 0

    def reset(self):
        self.forget_leader()
        self.cancel()
        self._excluded.clear()

    def cancel(self):
        self.phase = ElectionPhase.SETTLED

    def start(self, now, candidates):
        self._excluded.clear()
        return self._select_candidate(now, candidates)

    def tick(self, now, candidates):
        if not self.is_running:
            return []
        if now < self._deadline and self._is_candidate_available(candidates):
            return []
        if self.phase is ElectionPhase.AWAITING_OBJECTION:
            best = self._best(candidates)
            if best is None or best.robot_id == self._robot_id:
                return self._claim(candidates)
        else:
            self._excluded.add(self._candidate_id)
        return self._select_candidate(now, candidates)

    def on_request(self, sender, epoch, now, candidates):
        self._highest_epoch = max(self._highest_epoch, epoch)
        actions = [AcknowledgeElection(sender.robot_id)]
        if self.is_leader and not self.is_running:
            return [*actions, ClaimLeadership(self.epoch)]
        if self.phase is ElectionPhase.AWAITING_OBJECTION:
            own = next((c for c in candidates if c.robot_id == self._robot_id), None)
            if own is not None and sender.rank > own.rank:
                self._wait_for(sender.robot_id, ElectionPhase.AWAITING_CLAIM, now)
        elif not self.is_running and self.leader_id == 0:
            actions += self.start(now, candidates)
        return actions

    def on_acknowledge(self, sender_id, now):
        if self.phase is ElectionPhase.AWAITING_REPLY and sender_id == self._candidate_id:
            self._wait_for(sender_id, ElectionPhase.AWAITING_CLAIM, now)

    def on_claim(self, leader_id, epoch, score):
        self._highest_epoch = max(self._highest_epoch, epoch)
        same_leader = epoch == self.epoch and leader_id == self.leader_id
        newer = epoch > self.epoch
        stronger = epoch == self.epoch and (score, leader_id) > (
            self.leader_score,
            self.leader_id,
        )
        if not (same_leader or newer or stronger):
            return False
        self.leader_id, self.epoch, self.leader_score = leader_id, epoch, score
        self.phase = ElectionPhase.SETTLED
        return True

    def _best(self, candidates):
        eligible = [c for c in candidates if c.robot_id not in self._excluded]
        return max(eligible, key=lambda candidate: candidate.rank, default=None)

    def _is_candidate_available(self, candidates):
        waiting_for_self = self.phase is ElectionPhase.AWAITING_OBJECTION
        return waiting_for_self or any(c.robot_id == self._candidate_id for c in candidates)

    def _select_candidate(self, now, candidates):
        best = self._best(candidates)
        if best is None or best.robot_id == self._robot_id:
            self._wait_for(self._robot_id, ElectionPhase.AWAITING_OBJECTION, now)
            return []
        self._wait_for(best.robot_id, ElectionPhase.AWAITING_REPLY, now)
        return [RequestElection(best.robot_id)]

    def _wait_for(self, candidate_id, phase, now):
        waits_for_claim = phase is ElectionPhase.AWAITING_CLAIM
        self._candidate_id = candidate_id
        self.phase = phase
        self._deadline = now + (self._claim_timeout if waits_for_claim else self._reply_timeout)

    def _claim(self, candidates):
        own = next((c for c in candidates if c.robot_id == self._robot_id), None)
        self.epoch = self._highest_epoch = self._highest_epoch + 1
        self.leader_id = self._robot_id
        self.leader_score = own.score if own else 0.0
        self.phase = ElectionPhase.SETTLED
        return [ClaimLeadership(self.epoch)]
