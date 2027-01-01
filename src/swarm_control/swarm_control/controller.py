import math
from dataclasses import dataclass

from swarm_common.angles import to_body_frame
from swarm_common.types import MissionPhase, Pose2D

from swarm_control.motion import STOPPED, Velocity, brake, clamp, limit
from swarm_control.potential_field import PotentialField
from swarm_control.tracking import FormationFollower, PurePursuit

NAVIGATION_PHASES = frozenset({MissionPhase.NAVIGATING, MissionPhase.REPLANNING})


@dataclass(frozen=True)
class SpeedSettings:
    max_speed: float
    leader_speed_ratio: float
    lag_tolerance: float
    lag_limit: float
    lag_speed_ratio: float
    max_reverse_speed: float
    max_angular_speed: float
    approach_cruise_speed: float
    approach_contact_speed: float
    approach_slow_distance: float
    approach_range_scale: float
    approach_lookahead: float
    brake_distance: float
    peer_brake_distance: float
    peer_brake_angle: float
    peer_slow_distance: float
    peer_slow_ratio: float
    approach_peer_clearance: float
    recovery_stall_time: float
    leader_recovery_stall_time: float
    recovery_clearance: float
    station_mask_distance: float
    peer_mask_radius: float
    follower_idle_distance: float
    body_radius: float


@dataclass(frozen=True)
class RangeReading:
    angle: float
    distance: float


@dataclass(frozen=True)
class ControlInput:
    pose: Pose2D
    phase: MissionPhase
    is_leader: bool = False
    path: tuple = ()
    formation_lag: float = 0.0
    stall_time: float = 0.0
    formation_target: Pose2D | None = None
    approach_target: Pose2D | None = None
    readings: tuple = ()
    peers: tuple = ()
    yielding_peers: tuple = ()
    mapped_points: tuple = ()
    stop_requested: bool = False


class MotionController:
    def __init__(self, gains, speeds, field_settings, sensor_offset):
        self._speeds = speeds
        self._sensor_offset = sensor_offset
        self._pursuit = PurePursuit(gains)
        self._follower = FormationFollower(gains)
        self._field = PotentialField(field_settings)
        self._priority_scale = field_settings.priority_scale

    def command(self, seen):
        if seen.stop_requested:
            return STOPPED
        approaching = seen.phase is MissionPhase.FINAL_APPROACH
        nominal = self._nominal(seen)
        if nominal is None:
            return STOPPED
        peers = self._peer_offsets(seen)
        if self._should_back_out(seen, peers):
            return Velocity(-self._speeds.max_reverse_speed, 0.0)
        obstacles = self._static_readings(seen, approaching)
        scale = self._speeds.approach_range_scale if approaching else 1.0
        adjusted = self._field.adjust(nominal, self._field.force(obstacles, peers, scale))
        limited = limit(
            adjusted,
            self._speeds.max_speed,
            self._speeds.max_reverse_speed,
            self._speeds.max_angular_speed,
        )
        forward_limit = self._speeds.max_speed * self._peer_speed_ratio(peers, approaching)
        limited = Velocity(min(limited.linear, forward_limit), limited.angular)
        if seen.is_leader and not approaching:
            limited = self._wait_for_followers(limited, seen.formation_lag)
        if approaching:
            return limited
        return brake(limited, self._front_distance(seen), self._speeds.brake_distance)

    def wants_to_move(self, seen):
        if seen.stop_requested:
            return False
        if seen.phase is MissionPhase.FINAL_APPROACH:
            return seen.approach_target is not None
        if seen.phase not in NAVIGATION_PHASES:
            return False
        if seen.is_leader:
            return True
        target = seen.formation_target
        idle_distance = self._speeds.follower_idle_distance
        return target is not None and math.dist(target.point, seen.pose.point) > idle_distance

    def _nominal(self, seen):
        if seen.phase is MissionPhase.FINAL_APPROACH and seen.approach_target:
            return self._approach(seen.pose, seen.approach_target)
        if seen.phase not in NAVIGATION_PHASES:
            return None
        if seen.is_leader:
            speed = self._speeds.max_speed * self._speeds.leader_speed_ratio
            return self._pursuit.command(seen.pose, seen.path, speed) if seen.path else None
        if seen.formation_target is None:
            return None
        return self._follower.command(seen.pose, seen.formation_target, self._speeds.max_speed)

    def _peer_offsets(self, seen):
        return [
            (
                *to_body_frame(seen.pose, peer.point),
                self._priority_scale if peer in seen.yielding_peers else 1.0,
            )
            for peer in seen.peers
        ]

    def _wait_for_followers(self, velocity, lag):
        speeds = self._speeds
        excess = (lag - speeds.lag_tolerance) / (speeds.lag_limit - speeds.lag_tolerance)
        slowdown = clamp(excess, 0.0, 1.0) * (1.0 - speeds.lag_speed_ratio)
        return Velocity(velocity.linear * (1.0 - slowdown), velocity.angular)

    def _approach(self, pose, contact):
        into_x, into_y = math.cos(contact.yaw), math.sin(contact.yaw)
        remaining = (contact.x - pose.x) * into_x + (contact.y - pose.y) * into_y
        reach = max(remaining, 0.0) + self._speeds.approach_slow_distance
        line = (
            (contact.x - reach * into_x, contact.y - reach * into_y),
            (contact.x + reach * into_x, contact.y + reach * into_y),
        )
        slow = remaining <= self._speeds.approach_slow_distance
        speed = self._speeds.approach_contact_speed if slow else self._speeds.approach_cruise_speed
        return self._pursuit.command(pose, line, speed, self._speeds.approach_lookahead)

    def _static_readings(self, seen, approaching):
        kept = []
        for reading in seen.readings:
            if not math.isfinite(reading.distance):
                continue
            if self._is_static(self._hit_point(seen.pose, reading), seen, approaching):
                kept.append(reading)
        return kept + self._unseen_obstacle(seen, approaching)

    def _unseen_obstacle(self, seen, approaching):
        edge = max((abs(reading.angle) for reading in seen.readings), default=0.0)
        candidates = []
        for point in seen.mapped_points:
            if not self._is_static(point, seen, approaching):
                continue
            x, y = to_body_frame(seen.pose, point)
            bearing = math.atan2(y, x)
            if abs(bearing) > edge:
                distance = max(math.hypot(x, y) - self._speeds.body_radius, 0.0)
                candidates.append(RangeReading(bearing, distance))
        return sorted(candidates, key=lambda reading: reading.distance)[:1]

    def _is_static(self, point, seen, approaching):
        if any(math.dist(point, p.point) <= self._speeds.peer_mask_radius for p in seen.peers):
            return False
        return not (approaching and self._is_station(point, seen.approach_target))

    def _hit_point(self, pose, reading):
        cosine, sine = math.cos(pose.yaw), math.sin(pose.yaw)
        x = self._sensor_offset + reading.distance * math.cos(reading.angle)
        y = reading.distance * math.sin(reading.angle)
        return pose.x + cosine * x - sine * y, pose.y + sine * x + cosine * y

    def _is_station(self, point, contact):
        depth = (point[0] - contact.x) * math.cos(contact.yaw) + (
            point[1] - contact.y
        ) * math.sin(contact.yaw)
        return depth >= -self._speeds.station_mask_distance

    def _peer_speed_ratio(self, peers, approaching):
        speeds = self._speeds
        ratio = 1.0
        for x, y, _ in peers:
            beside = approaching and abs(y) > speeds.approach_peer_clearance
            if x <= 0.0 or beside:
                continue
            distance = math.hypot(x, y)
            span = speeds.peer_slow_distance - speeds.peer_brake_distance
            share = clamp((distance - speeds.peer_brake_distance) / span, 0.0, 1.0)
            in_front = abs(math.atan2(y, x)) <= speeds.peer_brake_angle
            ratio = min(ratio, share if in_front else max(share, speeds.peer_slow_ratio))
        return ratio

    def _should_back_out(self, seen, peers):
        speeds = self._speeds
        leads = seen.is_leader and seen.phase in NAVIGATION_PHASES
        patience = speeds.leader_recovery_stall_time if leads else speeds.recovery_stall_time
        if seen.stall_time < patience:
            return False
        mapped = [to_body_frame(seen.pose, point) for point in seen.mapped_points]
        behind = [(x, y) for x, y, *_ in (*peers, *mapped) if x < 0.0]
        clearance = speeds.recovery_clearance
        return all(math.hypot(x, y) > clearance for x, y in behind)

    def _front_distance(self, seen):
        front = min(seen.readings, key=lambda reading: abs(reading.angle), default=None)
        return front.distance if front else math.inf
