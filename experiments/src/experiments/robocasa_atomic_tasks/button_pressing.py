"""
Pressing a button with the fingertips of the PandaOmron: how it stands and holds its
hand, and the steps it takes.
"""

from __future__ import annotations

import dataclasses
import math
from dataclasses import dataclass, field

import numpy as np
from numpy.typing import NDArray

from coraplex.plans.executors import PlanOutcome
from experiments.robocasa_atomic_tasks.episode import RoboCasaEpisode
from experiments.robocasa_atomic_tasks.exceptions import NoClearStandAtTheButton
from experiments.robocasa_atomic_tasks.skills import (
    PressAction,
    StandAction,
    WithdrawAction,
)
from experiments.robocasa_atomic_tasks.stands import StandCandidates
from krrood.patterns.classproperty import classproperty
from krrood.parametrization.trials.records import TrialParameters
from krrood_spatial_math.spatial_types_2_dimensional import Pose2Dimensional
from semantic_digital_twin.world_description.world_entity import Body

# %% how the robot stands and holds its hand


@dataclass(kw_only=True)
class PressParameters(TrialParameters):
    """
    How the robot stands and holds its hand while it presses a button.
    """

    stand_distance: float
    """
    How far in front of the button the base stands, in meters.
    """

    stand_offset_to_the_left: float
    """
    How far to the robot's left of the button the base stands, in meters.
    """

    stand_turn: float
    """
    How far the line from the button to the base is turned from straight out of the
    kitchen, in radians.
    """

    downward_tilt: float
    """
    How far the fingertips point down, in radians.
    """

    hand_turn: float
    """
    How far the hand is turned about the way the fingertips come in, in radians; the
    fingers close level where it is zero.
    """

    hold_base: bool
    """
    Whether the base stands still while the arm reaches for the button.
    """


@dataclass(kw_only=True)
class LearnedPresses:
    """
    Ways to press a button, those the trials of ``run_button_campaign.py`` found to work
    most often first.
    """

    presses: list[PressParameters]
    """
    The ways, in the order they are tried.
    """

    @classproperty
    def from_an_open_side(cls) -> LearnedPresses:
        """
        For a button nothing hangs over, such as those of the microwave and the blender,
        0.7 m to 1.1 m before which the robot finds a clear stand.
        """
        return cls(
            presses=[
                PressParameters(
                    stand_distance=0.98,
                    stand_offset_to_the_left=0.25,
                    stand_turn=-0.17,
                    downward_tilt=0.26,
                    hand_turn=-1.3,
                    hold_base=False,
                ),
                PressParameters(
                    stand_distance=1.11,
                    stand_offset_to_the_left=0.14,
                    stand_turn=-0.3,
                    downward_tilt=-0.11,
                    hand_turn=2.28,
                    hold_base=True,
                ),
                PressParameters(
                    stand_distance=0.85,
                    stand_offset_to_the_left=-0.2,
                    stand_turn=-0.08,
                    downward_tilt=0.0,
                    hand_turn=2.19,
                    hold_base=False,
                ),
                PressParameters(
                    stand_distance=0.71,
                    stand_offset_to_the_left=0.27,
                    stand_turn=0.59,
                    downward_tilt=0.35,
                    hand_turn=2.02,
                    hold_base=False,
                ),
            ]
        )

    @classproperty
    def below_a_cabinet(cls) -> LearnedPresses:
        """
        For a button close below a wall cabinet, such as that of the coffee machine,
        which the arm reaches from the right, slanting down.
        """
        return cls(
            presses=[
                PressParameters(
                    stand_distance=0.99,
                    stand_offset_to_the_left=-0.21,
                    stand_turn=0.17,
                    downward_tilt=0.38,
                    hand_turn=1.79,
                    hold_base=True,
                ),
                PressParameters(
                    stand_distance=0.83,
                    stand_offset_to_the_left=-0.28,
                    stand_turn=-0.09,
                    downward_tilt=0.31,
                    hand_turn=1.36,
                    hold_base=False,
                ),
            ]
        )


# %% pressing


@dataclass(kw_only=True)
class ButtonPresser:
    """
    Presses one button of a physically simulated episode.
    """

    episode: RoboCasaEpisode
    """
    The episode, physically simulated.
    """

    geom_name: str
    """
    The name RoboCasa gives the geom of the button.
    """

    parameters: PressParameters
    """
    How the robot stands and holds its hand.
    """

    distance_left: float | None = field(default=None, init=False)
    """
    How far from the button the fingertips ended up in the last press, in meters;
    ``None`` before it.
    """

    button_was_touched: bool = field(default=False, init=False)
    """
    Whether the fingertips rested on the button in the last press.
    """

    def button_body(self) -> Body:
        """
        :return: The body of the world the button's geom belongs to.
        """
        model = self.episode.environment.sim.model
        return self.episode.world.get_body_by_name(
            name=model.body_id2name(
                model.geom_bodyid[model.geom_name2id(self.geom_name)]
            )
        )

    def approach(self) -> NDArray[np.float64]:
        """
        :return: The direction the fingertips come in along, in the world's root frame.
        """
        level = self.episode.stands.kitchen_direction
        tilt = self.parameters.downward_tilt
        return math.cos(tilt) * level - math.sin(tilt) * np.array([0.0, 0.0, 1.0])

    def clear_stand(self) -> Pose2Dimensional | None:
        """
        :return: Where the base stands; ``None`` if the robot does not keep clear of the
            kitchen there.
        """
        finder = dataclasses.replace(
            self.episode.stands,
            candidates=StandCandidates(
                distances=(self.parameters.stand_distance,),
                offsets_to_the_left=(self.parameters.stand_offset_to_the_left,),
                turns=(self.parameters.stand_turn,),
                number=1,
            ),
        )
        poses = finder.stands_facing(self.episode.geom_center(self.geom_name))
        return Pose2Dimensional.from_pose(pose=poses[0]) if poses else None

    def press(self) -> PlanOutcome:
        """
        Walk to the button, press it, tell RoboCasa's fixtures about the contact while
        the fingertips rest on it, and withdraw.

        :return: How the steps ended.
        :raises NoClearStandAtTheButton: If the robot has no clear place to stand.
        """
        stand = self.clear_stand()
        if stand is None:
            raise NoClearStandAtTheButton(geom_name=self.geom_name)
        episode = self.episode
        episode.judge.mirror.synchronize()
        approach = self.approach()
        point = episode.geom_entry_point(self.geom_name, approach)
        placement = dict(
            point=point,
            approach=approach,
            arm=episode.arm,
            hand_turn=self.parameters.hand_turn,
            hold_base=self.parameters.hold_base,
        )
        with episode.allowances.gripper_may_touch(
            episode.arm, episode.fixtures.bodies_around(self.button_body())
        ):
            outcome = episode.run(
                [
                    episode.create_parking_step(),
                    StandAction(planar_goal_pose=stand),
                    PressAction(**placement),
                ]
            )
            self.distance_left = float(np.linalg.norm(episode.tool_position - point))
            self.button_was_touched = episode.fingertips_touch(point)
            if not self.button_was_touched:
                return outcome
            with episode.judge.pressing(self.geom_name):
                episode.judge.update_fixture_states()
            outcome = episode.run([WithdrawAction(**placement)])
            episode.judge.update_fixture_states()
        return outcome
