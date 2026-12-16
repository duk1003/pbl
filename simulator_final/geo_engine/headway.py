"""Time between successive vehicles leaving one lane."""

from fractions import Fraction

# About 1,800 vehicles per hour of green and lane, close to measured saturation flow.
DISCHARGE_SECONDS = 2


def headway_ticks(seconds, time_step):
    """A lane releases at most one vehicle per step, however short the headway."""
    if not 0 < seconds <= 60:
        raise ValueError("차로당 통과 간격은 0초보다 크고 60초 이하여야 합니다.")
    ticks = max(Fraction(1), Fraction(seconds) / time_step)
    return ticks.numerator if ticks.denominator == 1 else ticks


def next_departure(free_at, tick, headway):
    # A departure rounded up to a whole step keeps its fraction, so the average headway stays exact.
    return (free_at if tick - free_at < 1 else tick) + headway


def remaining_headway(free_at, tick):
    """The part of a lane's state that can still affect a later departure."""
    return free_at - tick if tick - free_at < 1 else 0
