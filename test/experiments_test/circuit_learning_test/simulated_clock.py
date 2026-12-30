"""
A clock tests move by hand.
"""

from __future__ import annotations

# %% imports
from dataclasses import dataclass

# %% clock


@dataclass(kw_only=True)
class SimulatedClock:
    """
    A clock that only advances when it is told to.
    """

    seconds: float = 0.0
    """
    The current time.
    """

    def monotonic(self) -> float:
        """
        :return: The current time, as :func:`time.monotonic` returns it.
        """
        return self.seconds
