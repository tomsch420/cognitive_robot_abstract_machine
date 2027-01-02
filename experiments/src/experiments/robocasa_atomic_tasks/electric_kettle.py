"""
The electric kettle tasks of RoboCasa (``kitchen_electric_kettle.py``): the robot pushes
the kettle's switch down, springs its lid open by the lid's button, and swings it shut.
"""

from __future__ import annotations

import logging
import math
from dataclasses import dataclass

import numpy as np

from experiments.robocasa_atomic_tasks.episode import RoboCasaEpisode
from experiments.robocasa_atomic_tasks.push_down import PushDown, PushOverAndDown
from experiments.robocasa_atomic_tasks.robocasa_names import FixtureJointRole
from experiments.robocasa_atomic_tasks.tasks import DoorShareTask, JointGoal, PushTask

logger = logging.getLogger(__name__)

# %% the switch


@dataclass
class TurnOnElectricKettle(PushTask):
    """
    Push the kettle's switch fully down.
    """

    tilts: tuple[float, ...] = (5 * math.pi / 12, 4 * math.pi / 9, 7 * math.pi / 18)
    """
    How far the hand leans back towards the robot in one attempt after another, in
    radians.
    """

    turn_towards_the_kettle: float = math.pi / 4
    """
    How far the hand turns from facing the kitchen towards the kettle beside the switch,
    in radians, which keeps the wide hand clear of the kettle.
    """

    distance_from_the_kettle: float = 0.01
    """
    How far beside the middle of the switch, away from the kettle, the fingertips press,
    in metres.
    """

    height_above_the_switch: float = 0.025
    """
    How far above the switch the fingertips are slid in below the handle, in metres.
    """

    distance_slid_in: float = 0.08
    """
    How far the fingertips are slid in, in metres.
    """

    def pushed_joint(self, episode: RoboCasaEpisode) -> JointGoal:
        name = episode.environment.electric_kettle._joint_names[FixtureJointRole.SWITCH]
        return JointGoal(name, episode.joints.world_position_at_share(name, 1.0))

    def pushing_down(self, episode: RoboCasaEpisode, *, goal: JointGoal) -> PushDown:
        """
        Differs from :meth:`PushTask.pushing_down` in sliding the fingertips in almost
        level and past the kettle, whose handle stands right above the switch.
        """
        away = self.away_from_the_kettle(episode, switch_joint_name=goal.joint_name)
        return PushDown(
            episode=episode,
            joint_name=goal.joint_name,
            goal_position=goal.world_position,
            tilts=self.tilts,
            hand_turn=0.0,
            level_direction=math.cos(self.turn_towards_the_kettle)
            * episode.stands.kitchen_direction
            - math.sin(self.turn_towards_the_kettle) * away,
            beside_the_center=self.distance_from_the_kettle * away,
            height_above_the_part=self.height_above_the_switch,
            distance_slid_in=self.distance_slid_in,
        )

    def away_from_the_kettle(
        self, episode: RoboCasaEpisode, *, switch_joint_name: str
    ) -> np.ndarray:
        """
        :param episode: The episode the task is performed in.
        :param switch_joint_name: The name RoboCasa gives the joint of the switch.
        :return: The direction sideways from the kettle to its switch.
        """
        switch = episode.joints.connection(switch_joint_name)
        sideways = np.cross([0.0, 0.0, 1.0], episode.stands.kitchen_direction)
        from_the_kettle = episode.bounds.center_of(
            switch.child
        ) - episode.bounds.center_of(switch.parent)
        return math.copysign(1.0, from_the_kettle @ sideways) * sideways


# %% the lid


@dataclass
class ElectricKettleLidTask(DoorShareTask):
    """
    A task about the lid of the electric kettle, which hangs from a level hinge.
    """

    def joint_names(self, episode: RoboCasaEpisode) -> list[str]:
        return [episode.environment.electric_kettle._joint_names[FixtureJointRole.LID]]


@dataclass(kw_only=True)
class CloseElectricKettleLid(ElectricKettleLidTask):
    """
    Swing the kettle's open lid shut.
    """

    share: float = 0.0

    def solve(self, episode: RoboCasaEpisode) -> None:
        """
        Differs from :meth:`DoorShareTask.solve` in pushing the lid over from behind and
        then down when the episode is simulated physically.
        """
        if not episode.physically_simulated:
            super().solve(episode)
            return
        [goal] = self.joint_goals(episode)
        PushOverAndDown(
            pushing_down=PushDown(
                episode=episode,
                joint_name=goal.joint_name,
                goal_position=goal.world_position,
                depth_on_the_part=math.inf,
                goal_share=0.99,
            )
        ).perform()


@dataclass
class OpenElectricKettleLid(ElectricKettleLidTask):
    """
    Spring the kettle's lid open by the button on its handle.
    """

    share: float = 1.0

    distance_from_the_handle: float = 0.008
    """
    How far beyond the middle of the button the fingertips are set on it, in metres, to
    stay clear of the handle standing out beside the button.
    """

    pressed_share: float = 0.5
    """
    Which share of its travel the button has to go down.
    """

    def solve(self, episode: RoboCasaEpisode) -> None:
        """
        Differs from :meth:`DoorShareTask.solve` in pressing the lid's button when the
        episode is simulated physically, whereupon RoboCasa's kettle opens the lid.
        """
        if not episode.physically_simulated:
            super().solve(episode)
            return
        [lid] = self.joint_names(episode)
        button = episode.environment.electric_kettle._joint_names[
            FixtureJointRole.LID_BUTTON
        ]
        outwards = episode.bounds.center_of(
            episode.joints.part_moved_by(button).root
        ) - episode.bounds.center_of(episode.joints.part_moved_by(lid).root)
        outwards[2] = 0.0
        PushDown(
            episode=episode,
            joint_name=button,
            goal_position=episode.joints.world_position_at_share(button, 1.0),
            goal_share=self.pressed_share,
            beside_the_center=self.distance_from_the_handle
            * outwards
            / np.linalg.norm(outwards),
        ).perform()
        episode.self_moving_joints.append(lid)
