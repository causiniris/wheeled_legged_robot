"""Voltage-mode wheel drive used by the articulated simulation."""

from dataclasses import dataclass
from math import copysign


@dataclass(frozen=True)
class Motor:
    # Left-wheel bench model. The right-wheel default is provisional.
    resistance_ohm: float = 3.1325
    ke: float = 0.02450
    kt: float = 0.03675
    damping: float = 7.677e-5
    dead_positive_v: float = 0.05
    dead_negative_v: float = 0.05
    coulomb_nm: float = 0.0

    def output(self, uq_v, bus_v, omega, enabled):
        drag = self.damping * omega
        if abs(omega) > 1e-6:
            drag += copysign(self.coulomb_nm, omega)
        if not enabled:
            return 0.0, 0.0, -drag
        # Half-bus headroom is a placeholder pending voltage mapping.
        limit = min(3.0, bus_v * 0.5)
        limited = max(-limit, min(limit, uq_v))
        dead = self.dead_positive_v if limited >= 0 else self.dead_negative_v
        effective = copysign(max(abs(limited) - dead, 0.0), limited)
        torque = self.kt / self.resistance_ohm * (effective - self.ke * omega) - drag
        return limited, effective, torque
