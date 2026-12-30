"""V9 race scoring for offline review only. No judge inputs on the flight path."""
from decimal import Decimal, ROUND_HALF_UP

_POINTS = {"red": 10, "green": 14, "blue": 8}
_IDS = {"G1", "G2", "G3", "G4", "G5", "G6", "T1", "T2"}


def score(passes, stopped_at=None, valid_landing=False, touches=(), valid=True):
    """passes = [(gate number, kind, elapsed seconds), ...] in event order.

    Include only complete forward crossings, with or without contact. stopped_at
    must measure through actual propeller stop. Round the time only after
    comparing with the original deadline.
    """
    expected = 1
    gates = landing = speed = 0
    penalty = len(set(touches) & _IDS)
    end = min(120, stopped_at) if stopped_at is not None else 120
    for number, kind, t in passes:
        if number == expected and expected <= 6 and 0 <= t <= end:
            gates += _POINTS[kind]
            expected += 1
    if (expected > 1 and valid_landing and stopped_at is not None and
            0 <= stopped_at <= 120):
        landing = 10
        if expected == 7:
            elapsed = Decimal(str(stopped_at)).quantize(Decimal(".1"), rounding=ROUND_HALF_UP)
            speed = float(min(Decimal(30), (120 - elapsed)/3).quantize(
                Decimal(".01"), rounding=ROUND_HALF_UP))
    if not valid:
        gates = landing = speed = penalty = 0
        expected = 1
    return dict(passed=expected-1, gates=gates, landing=landing, speed=speed,
                penalty=penalty, total=max(0, gates+landing+speed-penalty))
