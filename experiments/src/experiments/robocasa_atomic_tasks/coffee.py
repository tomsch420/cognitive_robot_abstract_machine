"""
A PR2 performs RoboCasa's coffee machine tasks (``kitchen_coffee.py``): it puts a mug
under the coffee machine's spout, takes it from there onto the counter, or presses the
machine's start button.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from experiments.robocasa_atomic_tasks.button_pressing import LearnedPresses
from experiments.robocasa_atomic_tasks.episode import RoboCasaEpisode
from experiments.robocasa_atomic_tasks.from_above import Destination
from experiments.robocasa_atomic_tasks.geometry import CoordinateBounds
from experiments.robocasa_atomic_tasks.pick_place import (
    OntoCounterFromAbove,
    ReachingIntoAnOpening,
    UnderACeiling,
)
from experiments.robocasa_atomic_tasks.robocasa_names import FixturePartSuffix
from experiments.robocasa_atomic_tasks.tasks import PressTask

# %% the mug


@dataclass(kw_only=True)
class CoffeeSetupMug(ReachingIntoAnOpening):
    """
    Take the mug from the counter and put it under the coffee machine's spout, the hand
    leaning back from under the machine's head.
    """

    distance_from_the_middle: float = 0.028
    """
    How far the mug may end up from the middle of the drip tray along each horizontal
    axis, in metres, which keeps it within the 4 cm RoboCasa allows.
    """

    def spots(self, episode: RoboCasaEpisode) -> list[np.ndarray]:
        environment = episode.environment
        machine = environment.coffee_machine
        episode.judge.mirror.synchronize()
        model, data = environment.sim.model, environment.sim.data
        site = model.site_name2id(
            f"{machine.naming_prefix}{FixturePartSuffix.COFFEE_RECEPTACLE_SITE}"
        )
        return [np.array(data.site_xpos[site], dtype=float)]

    def destination(self, episode: RoboCasaEpisode) -> Destination:
        [spot] = self.spots(episode)
        room = np.array([self.distance_from_the_middle] * 2 + [0.0])
        return Destination(
            bodies=episode.fixtures.bodies_of(episode.environment.coffee_machine),
            spots=[spot],
            bounds=CoordinateBounds(lower=spot - room, upper=spot + room),
        )


@dataclass(kw_only=True)
class CoffeeServeMug(UnderACeiling, OntoCounterFromAbove):
    """
    Take the mug from under the coffee machine's spout and put it on the counter.
    """


# %% the start button


@dataclass
class StartCoffeeMachine(PressTask):
    """
    Press the coffee machine's start button.
    """

    learned_presses: LearnedPresses = field(
        default_factory=lambda: LearnedPresses.below_a_cabinet
    )
    """
    Differs from :attr:`~experiments.robocasa_atomic_tasks.tasks.PressTask.
    learned_presses` in coming in below the cabinet over the machine.
    """

    def button_geom(self, episode: RoboCasaEpisode) -> str:
        machine = episode.environment.coffee_machine
        return f"{machine.naming_prefix}{machine._start_button_names[0]}"
