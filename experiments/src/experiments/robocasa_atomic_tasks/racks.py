"""
The task of sliding a fixture's rack, which is pulled out by its front bar.
"""

from __future__ import annotations

import logging
from abc import ABC, abstractmethod
from dataclasses import dataclass

from typing_extensions import TYPE_CHECKING

from experiments.robocasa_atomic_tasks.episode import RoboCasaEpisode
from experiments.robocasa_atomic_tasks.oven_rack import (
    OvenRack,
    PullTheOvenRackOutAction,
)
from experiments.robocasa_atomic_tasks.robocasa_names import FixtureJointRole
from experiments.robocasa_atomic_tasks.tasks import DoorShareTask, JointGoal

if TYPE_CHECKING:
    from robocasa.models.fixtures import Fixture

logger = logging.getLogger(__name__)

# %% sliding a rack


@dataclass(kw_only=True)
class SlideRackTask(DoorShareTask, ABC):
    """
    Pull a fixture's rack fully out, or push it fully in, as RoboCasa asks.
    """

    first_tilt: float = PullTheOvenRackOutAction.first_tilt
    """
    See :attr:`~experiments.robocasa_atomic_tasks.oven_rack.PullTheOvenRackOutAction.
    first_tilt`.
    """

    downward_tilt: float = 0.6
    """
    Differs from :attr:`DoorShareTask.downward_tilt` in coming from above, so that the
    wrist stays clear of the open door below the rack.
    """

    attempts: int = 3
    """
    How often the robot takes hold of the rack at most, starting over
    where a pull failed.
    """

    out_tolerance: float = 0.01
    """
    How short of fully out the rack may be left where the robot failed only afterwards,
    in metres.
    """

    @abstractmethod
    def fixture(self, *, episode: RoboCasaEpisode) -> Fixture:
        """
        :param episode: The episode the task is performed in.
        :return: The fixture the rack slides out of.
        """

    @abstractmethod
    def rack_joint_name(self, *, episode: RoboCasaEpisode) -> str:
        """
        :param episode: The episode the task is performed in.
        :return: The name RoboCasa gives the joint the rack slides along.
        """

    def joint_names(self, episode: RoboCasaEpisode) -> list[str]:
        return [self.rack_joint_name(episode=episode)]

    def target_share(self, episode: RoboCasaEpisode) -> float:
        return 1.0 if episode.environment.should_pull else 0.0

    def separate_handles(self, episode: RoboCasaEpisode) -> None:
        """
        Differs from :meth:`DoorShareTask.separate_handles` in leaving the rack whole,
        which is taken by its front edge.
        """

    def solve(self, episode: RoboCasaEpisode) -> None:
        """
        Differs from :meth:`DoorShareTask.solve` in pulling the rack out by
        :class:`~experiments.robocasa_atomic_tasks.oven_rack.PullTheOvenRackOutAction`
        when the episode is simulated physically and RoboCasa asks for the rack to come
        out.
        """
        if not (episode.physically_simulated and episode.environment.should_pull):
            super().solve(episode)
            return
        [goal] = self.joint_goals(episode)
        joint = episode.joints.connection(goal.joint_name)
        for _ in range(self.attempts):
            with episode.allowances.hand_and_wrist_may_touch(
                arm=episode.arm, bodies=[joint.child]
            ):
                outcome = episode.run([self.rack_pull(episode=episode)])
                episode.let_physics_run()
                if abs(joint.position - goal.world_position) <= self.out_tolerance:
                    return
                logger.warning(
                    "The rack is at %.3f instead of %.3f after %s",
                    joint.position,
                    goal.world_position,
                    outcome.failure,
                )
                self.let_go(episode, handled=joint.child)
        outcome.raise_if_failed()

    def move_the_joint(self, episode: RoboCasaEpisode, *, goal: JointGoal) -> None:
        """
        Differs from :meth:`DoorShareTask.move_the_joint` in letting hand and wrist
        brush the open door below the rack as well.
        """
        door = episode.joints.connection(
            self.fixture(episode=episode)._joint_names[FixtureJointRole.DOOR]
        ).child
        with episode.allowances.hand_and_wrist_may_touch(
            arm=episode.arm, bodies=[door]
        ):
            super().move_the_joint(episode, goal=goal)

    def rack_pull(self, *, episode: RoboCasaEpisode) -> PullTheOvenRackOutAction:
        """
        :param episode: The episode the task is performed in.
        :return: A new action pulling the rack fully out in the episode.
        """
        joint_names = self.fixture(episode=episode)._joint_names
        knob_name = joint_names.get(FixtureJointRole.TEMPERATURE)
        return PullTheOvenRackOutAction(
            arm=episode.arm,
            first_tilt=self.first_tilt,
            touch_tolerance=self.touch_tolerance,
            rack=OvenRack(
                joint=episode.joints.connection(self.rack_joint_name(episode=episode)),
                door=episode.joints.connection(
                    joint_names[FixtureJointRole.DOOR]
                ).child,
                temperature_knob=(
                    None
                    if knob_name is None
                    else episode.joints.connection(knob_name).child
                ),
            ),
        )
