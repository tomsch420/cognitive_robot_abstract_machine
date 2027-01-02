"""
A PR2 performs RoboCasa's drawer tasks (``kitchen_drawer.py``): it pulls drawers and
racks out, or pushes them in, by their handles or front edges.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from typing_extensions import TYPE_CHECKING

from experiments.robocasa_atomic_tasks.episode import RoboCasaEpisode
from experiments.robocasa_atomic_tasks.push_down import PushInFromAbove
from experiments.robocasa_atomic_tasks.racks import SlideRackTask
from experiments.robocasa_atomic_tasks.robocasa_names import (
    FixtureJointRole,
    FridgeCompartment,
)
from experiments.robocasa_atomic_tasks.tasks import DoorShareTask

if TYPE_CHECKING:
    from robocasa.models.fixtures import Fixture

# %% drawers


@dataclass
class OpenDrawer(DoorShareTask):
    """
    Pull the drawer RoboCasa picked fully open.
    """

    def joint_names(self, episode: RoboCasaEpisode) -> list[str]:
        return list(episode.environment.drawer.door_joint_names)


@dataclass(kw_only=True)
class CloseDrawer(OpenDrawer):
    """
    Push the open drawer RoboCasa picked shut.
    """

    share: float = 0.0
    """
    See :attr:`~experiments.robocasa_atomic_tasks.tasks.DoorShareTask.share`.
    """

    def solve(self, episode: RoboCasaEpisode) -> None:
        """
        Differs from :meth:`DoorShareTask.solve` in first lifting the hand in a physical
        simulation.
        """
        if episode.physically_simulated:
            episode.lift_the_hand()
        super().solve(episode)


@dataclass
class OpenFridgeDrawer(DoorShareTask):
    """
    Pull the fridge's drawer RoboCasa checks most of the way open.
    """

    share: float = 0.85
    """
    See :attr:`~experiments.robocasa_atomic_tasks.tasks.DoorShareTask.share`; RoboCasa
    takes the drawer for open from 0.7 on.
    """

    def joint_names(self, episode: RoboCasaEpisode) -> list[str]:
        return episode.environment.fridge._get_drawer_joints(
            compartment=FridgeCompartment.FRIDGE, drawer_rack_index=-1
        )


@dataclass
class CloseFridgeDrawer(OpenFridgeDrawer):
    """
    Push the fridge's open drawer shut.
    """

    share: float = 0.0


# %% racks


@dataclass(kw_only=True)
class SlideDishwasherRack(SlideRackTask):
    """
    Pull the dishwasher's rack fully out, or push it fully in, as RoboCasa asks.
    """

    first_tilt: float = math.pi / 3
    """
    Steeper than for the oven, since the fingers come down on both sides of a wall.
    """

    def solve(self, episode: RoboCasaEpisode) -> None:
        """
        Differs from :meth:`SlideRackTask.solve` in pushing the rack in by fingertips
        let down between it and the open door when the episode is simulated physically.
        """
        if episode.environment.should_pull or not episode.physically_simulated:
            super().solve(episode)
            return
        [goal] = self.joint_goals(episode)
        PushInFromAbove(
            episode=episode,
            joint_name=goal.joint_name,
            goal_position=goal.world_position,
        ).perform()

    def fixture(self, *, episode: RoboCasaEpisode) -> Fixture:
        return episode.environment.dishwasher

    def rack_joint_name(self, *, episode: RoboCasaEpisode) -> str:
        return episode.environment.dishwasher._joint_names[FixtureJointRole.RACK]
