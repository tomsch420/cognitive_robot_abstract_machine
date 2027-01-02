"""
A PR2 performs RoboCasa's blender tasks (``kitchen_blender.py``): it takes the blender's
lid off and lays it on the counter, puts it back on the jar, or presses the blender's
power button.
"""

from __future__ import annotations

import math
from abc import ABC, abstractmethod
from dataclasses import dataclass

import numpy as np

from experiments.robocasa_atomic_tasks.episode import RoboCasaEpisode
from experiments.robocasa_atomic_tasks.from_above import Destination, MoveFromAbove
from experiments.robocasa_atomic_tasks.robocasa_names import FixturePartSuffix
from experiments.robocasa_atomic_tasks.tasks import PressTask, RoboCasaAtomicTask
from semantic_digital_twin.semantic_annotations.mixins import IsGraspable
from semantic_digital_twin.adapters.robocasa_dataset.mujoco_compat import (
    robocasa_version_assertions_relaxed,
)
from semantic_digital_twin.world_description.geometry import CoordinateBounds

with robocasa_version_assertions_relaxed():
    from robocasa.models.fixtures import FixtureType

# %% the lid


@dataclass(kw_only=True)
class BlenderLidTask(RoboCasaAtomicTask, ABC):
    """
    Take the blender's lid from above and put it somewhere else.
    """

    tilts: tuple[float, ...] = (math.pi / 4, 0.0, math.pi / 3)
    """
    See :attr:`~experiments.robocasa_atomic_tasks.from_above.MoveFromAbove.tilts`; the
    hand leans first, as a cabinet hangs above the blender.
    """

    touch_tolerance: float = 0.01
    """
    See :attr:`~experiments.robocasa_atomic_tasks.tasks.RoboCasaAtomicTask.
    touch_tolerance`.
    """

    knob_height: float = 0.028
    """
    How high the knob of the lid stands above its plate, in metres.
    """

    @staticmethod
    def lid(episode: RoboCasaEpisode) -> IsGraspable:
        """
        :param episode: An episode of a blender task.
        :return: The blender's lid, as it may be grasped.
        """
        lid = episode.environment.blender.blender_lid
        return episode.loose_part(f"{lid.name}{FixturePartSuffix.MAIN_BODY}")

    @abstractmethod
    def destination(self, *, episode: RoboCasaEpisode) -> Destination:
        """
        :param episode: The episode the task is performed in.
        :return: Where the lid goes, as everything stands now.
        """

    def solve(self, episode: RoboCasaEpisode) -> None:
        lid = self.lid(episode)
        if episode.physically_simulated:
            MoveFromAbove(
                episode=episode,
                graspable=lid,
                find_destination=lambda: self.destination(episode=episode),
                tilts=self.tilts,
                knob_height=self.knob_height,
            ).perform()
            return
        episode.pick_up(lid)
        episode.place(lid, self.destination(episode=episode).spots)


@dataclass(kw_only=True)
class OpenBlenderLid(BlenderLidTask):
    """
    Lift the lid off the blender's jar and lay it on the counter.
    """

    def destination(self, *, episode: RoboCasaEpisode) -> Destination:
        environment = episode.environment
        return Destination.from_counter(
            episode=episode,
            counter=environment.get_fixture(
                FixtureType.COUNTER, ref=environment.blender
            ),
            moved=self.lid(episode).root,
        )


@dataclass(kw_only=True)
class CloseBlenderLid(BlenderLidTask):
    """
    Take the lid from the counter and set it on the blender's jar.
    """

    centring_tolerance: float = 0.02
    """
    How far off the middle of the jar the lid may lie along either axis, in metres.
    """

    def destination(self, *, episode: RoboCasaEpisode) -> Destination:
        environment = episode.environment
        lid = self.lid(episode).root
        episode.judge.mirror.synchronize()
        spot = np.array(
            environment.blender.get_lid_closed_pos(environment), dtype=float
        )
        spot[2] -= (
            lid.global_pose.to_np()[2, 3] - episode.bounds.of_branch(lid).lower[2]
        )
        jar = [
            body
            for body in episode.fixtures.bodies_of(environment.blender)
            if body is not lid
        ]
        reach = self.centring_tolerance * np.array([1.0, 1.0, 0.0])
        return Destination(
            bodies=jar,
            spots=[spot],
            bounds=CoordinateBounds(lower=spot - reach, upper=spot + reach),
            raised_first=True,
        )


# %% the power button


@dataclass
class TurnOnBlender(PressTask):
    """
    Press the blender's power button.
    """

    def button_geom(self, episode: RoboCasaEpisode) -> str:
        blender = episode.environment.blender
        return f"{blender.name}{FixturePartSuffix.BLENDER_POWER_BUTTON}"
