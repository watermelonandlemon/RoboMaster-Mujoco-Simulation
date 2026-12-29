"""Clock arithmetic shared by the runtime and its diagnostic snapshots.

Keep raw timestamps in seconds. For comparisons, map each endpoint to the
nearest nanosecond (decimal ties to even) before subtraction. Simulation
time and the wall clock must not be mixed.
"""
from decimal import Context, Decimal
import math

_NS_PER_S = 1_000_000_000
# Float repr has at most 17 significant digits. Isolate scaling from caller precision.
_SCALE = Context(prec=24)


def checked_seconds(value):
    """Accept only finite nonnegative numeric timestamps from the wire."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError("simulation timestamp must be a number in seconds")
    try:
        value = float(value)
    except OverflowError as exc:
        raise ValueError("simulation timestamp outside float range") from exc
    if not math.isfinite(value) or value < 0:
        raise ValueError("simulation timestamp must be finite and nonnegative")
    return value


def _nanoseconds(value):
    # Decimal input rendering avoids a second binary rounding on scaling.
    seconds = Decimal(str(checked_seconds(value)))
    return round(_SCALE.scaleb(seconds, 9))


def signed_delta_s(current_s, previous_s):
    """Preserve the sign for directional tests, including clock rollback."""
    return (_nanoseconds(current_s) - _nanoseconds(previous_s)) / _NS_PER_S


def elapsed_s(current_s, previous_s):
    """No prior time means unbounded age. Rollback never yields negative age."""
    if previous_s is None:
        checked_seconds(current_s)
        return math.inf
    return max(0.0, signed_delta_s(current_s, previous_s))
