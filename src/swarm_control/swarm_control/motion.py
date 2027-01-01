from dataclasses import dataclass


@dataclass(frozen=True)
class Velocity:
    linear: float = 0.0
    angular: float = 0.0


STOPPED = Velocity()


def clamp(value, low, high):
    return min(max(value, low), high)


def limit(velocity, max_linear, max_reverse, max_angular):
    return Velocity(
        clamp(velocity.linear, -max_reverse, max_linear),
        clamp(velocity.angular, -max_angular, max_angular),
    )


def brake(velocity, front_distance, brake_distance):
    if front_distance < brake_distance:
        return Velocity(min(velocity.linear, 0.0), velocity.angular)
    return velocity
