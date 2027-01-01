"""
A PR2 performs RoboCasa's stove tasks (``kitchen_stove.py``): it takes hold of the knob
of a burner and turns it.

The tasks run in layout 2, whose cooktop has its knobs along its front edge; layout 1's
range has them on a panel at the back, beyond the reach of a PR2 standing clear of it.
"""

from __future__ import annotations

from dataclasses import dataclass, field, replace

from experiments.robocasa_atomic_tasks.episode import RoboCasaEpisode
from experiments.robocasa_atomic_tasks.knob_turning import (
    KnobParameters,
    KnobTurner,
)
from experiments.robocasa_atomic_tasks.tasks import JointGoal, JointGoalTask
from semantic_digital_twin.adapters.robocasa_dataset.mujoco_compat import (
    robocasa_version_assertions_relaxed,
)

with robocasa_version_assertions_relaxed():
    from robocasa.models.scenes.scene_registry import LayoutType

# %% the burners' knobs


@dataclass
class StoveKnobTask(JointGoalTask):
    """
    A task about the knob of the burner RoboCasa names.
    """

    layout: LayoutType = LayoutType.LAYOUT002

    @staticmethod
    def knob_joint_name(episode: RoboCasaEpisode) -> str:
        """
        :param episode: An episode of a stove task.
        :return: The name RoboCasa gives the joint of the knob the task is about.
        """
        stove = episode.environment.stove
        return f"{stove.naming_prefix}knob_{episode.environment.knob}_joint"


@dataclass(kw_only=True)
class RegraspedStoveKnobTask(StoveKnobTask):
    """
    A task whose knob a physically simulated robot takes again where the hand slips off.
    """

    straight_hold: KnobParameters = field(
        default_factory=lambda: KnobParameters(
            stand_distance=0.73,
            stand_offset_to_the_left=-0.16,
            approach_tilt=0.117,
            hand_turned_around=True,
            grasp_height=0.0026,
        )
    )
    """
    How the robot stands and takes a knob its fingers close on sideways.
    """

    tilted_hold: KnobParameters = field(
        default_factory=lambda: KnobParameters(
            stand_distance=0.73,
            stand_offset_to_the_left=-0.19,
            approach_tilt=0.43,
            hand_turned_around=True,
            grasp_height=0.006,
        )
    )
    """
    How the robot stands and takes a knob its fingers close on towards the kitchen,
    where a deep straight hold runs into the counter.
    """

    tilted_hold_from: float = 0.7
    """
    The :attr:`GraspedKnob.share_closing_towards_the_kitchen` from which on the knob is
    taken by :attr:`tilted_hold`.
    """

    def turner(self, *, episode: RoboCasaEpisode) -> KnobTurner:
        """
        :param episode: The episode, physically simulated.
        :return: What turns the knob, taking it by the hold that suits how it stands.
        """
        [goal] = self.joint_goals(episode)
        straight = KnobTurner(episode=episode, goal=goal, parameters=self.straight_hold)
        share = straight.grasped_knob().share_closing_towards_the_kitchen
        if share < self.tilted_hold_from:
            return straight
        return replace(straight, parameters=self.tilted_hold)

    def solve(self, episode: RoboCasaEpisode) -> None:
        """
        Differs from :meth:`JointGoalTask.solve` in taking the knob again where the hand
        slips off it, by :class:`~experiments.robocasa_atomic_tasks.knob_turning.
        KnobTurner`, when the episode is simulated physically.
        """
        if not episode.physically_simulated:
            super().solve(episode)
            return
        turner = self.turner(episode=episode)
        knob = episode.joints.part_moved_by(turner.goal.joint_name)
        with episode.allowances.gripper_may_touch(
            episode.arm, episode.fixtures.bodies_around(knob.root)
        ):
            turner.turn()


@dataclass
class TurnOnStove(StoveKnobTask):
    """
    Turn the knob of the burner RoboCasa names from off to on.
    """

    knob_position: float = 0.8
    """
    How far the knob is turned, in radians: RoboCasa counts a burner on from 0.35 rad.
    """

    def joint_goals(self, episode: RoboCasaEpisode) -> list[JointGoal]:
        name = self.knob_joint_name(episode)
        return [
            JointGoal(name, episode.joints.world_position_of(name, self.knob_position))
        ]


@dataclass(kw_only=True)
class TurnOffStove(RegraspedStoveKnobTask, TurnOnStove):
    """
    Turn the knob of the burner RoboCasa names back to off.
    """

    knob_position: float = 0.0
    """
    The position of a knob that is off, in radians.
    """


@dataclass(kw_only=True)
class LowerHeat(RegraspedStoveKnobTask):
    """
    Turn the knob of the burner under the kettle from high back to low heat.
    """

    low_heat_lower_bound: float = 0.35
    """
    The lowest knob position RoboCasa counts as low heat, in radians.
    """

    def joint_goals(self, episode: RoboCasaEpisode) -> list[JointGoal]:
        name = self.knob_joint_name(episode)
        low = (self.low_heat_lower_bound + episode.environment.stove.STOVE_HIGH_MIN) / 2
        return [JointGoal(name, episode.joints.world_position_of(name, low))]
