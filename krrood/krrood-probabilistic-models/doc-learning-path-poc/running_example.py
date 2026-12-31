"""
The example every page and video of the learning path uses: where a robot found a cup on
a kitchen counter.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
import numpy.typing as npt

from krrood.random_events.variable import Continuous

# %% the cup sightings


@dataclass(kw_only=True)
class CupSightings:
    """
    Where a robot found a cup on a two-metre kitchen counter, measured from its left
    end.

    Most cups are left near the sink, the rest near the coffee machine.
    """

    count: int = 200
    """
    How often the robot looked for the cup.
    """

    seed: int = 7
    """
    The seed the sightings are drawn with, so every page sees the same ones.
    """

    counter_length: float = 2.0
    """
    The length of the counter, in metres.
    """

    position: Continuous = field(default_factory=lambda: Continuous(name="position"))
    """
    The variable a sighting's position is a value of.
    """

    def positions(self) -> npt.NDArray[np.float64]:
        """
        :return: One row per sighting, one column: the cup's position, in metres.
        """
        generator = np.random.default_rng(self.seed)
        positions: list[float] = []
        while len(positions) < self.count:
            near_sink = generator.random() < 0.6
            position = (
                generator.normal(0.55, 0.15)
                if near_sink
                else generator.normal(1.55, 0.12)
            )
            if 0.0 <= position <= self.counter_length:
                positions.append(position)
        return np.array(positions).reshape(-1, 1)
