"""Simulation-only sampling-grid alignment."""
import math
from decimal import Decimal, ROUND_CEILING

def align_horizon(horizon):
    if not math.isfinite(horizon) or horizon <= 0:
        raise ValueError("Invalid prediction horizon")
    period = Decimal("0.1")
    return float((Decimal(str(horizon)) / period).to_integral_value(rounding=ROUND_CEILING) * period)
