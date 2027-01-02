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
from experiments.robocasa_atomic_tasks.push_down import PushAcrossAction, PushDown
from experiments.robocasa_atomic_tasks.robocasa_names import FixtureJointRole
from experiments.robocasa_atomic_tasks.skills import StandAction
from experiments.robocasa_atomic_tasks.tasks import DoorShareTask, JointGoal, PushTask
from krrood_spatial_math.spatial_types_2_dimensional import Pose2Dimensional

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

    steep_from: float = 0.8
    """
    How far open the lid stands from which on it is pushed over from behind before it is
    pushed down, in radians.
    """

    pushing_height_share: float = 0.5
    """
    At which share of the height of the open lid the fingertips push it over.
    """

    distance_behind_the_lid: float = 0.035
    """
    How far behind the open lid the fingertips start, in metres.
    """

    pushing_distance: float = 0.12
    """
    How far the fingertips move to push the lid over, in metres.
    """

    tilts: tuple[float, ...] = (math.pi / 3, math.pi / 4, 5 * math.pi / 12)
    """
    How far the hand leans back towards the robot in one attempt after another, in
    radians.
    """

    def solve(self, episode: RoboCasaEpisode) -> None:
        """
        Differs from :meth:`DoorShareTask.solve` in pushing the lid over from behind and
        then down when the episode is simulated physically.
        """
        if not episode.physically_simulated:
            super().solve(episode)
            return
        [goal] = self.joint_goals(episode)
        pushing_down = PushDown(
            episode=episode,
            joint_name=goal.joint_name,
            goal_position=goal.world_position,
            depth_on_the_part=math.inf,
            goal_share=0.99,
        )
        for attempt, tilt in enumerate(self.tilts):
            if pushing_down.joint.position < self.steep_from:
                break
            self.push_over(
                episode, joint_name=goal.joint_name, tilt=tilt, attempt=attempt
            )
            pushing_down.withdraw()
        pushing_down.perform()

    def push_over(
        self, episode: RoboCasaEpisode, *, joint_name: str, tilt: float, attempt: int
    ) -> None:
        """
        Push the upright lid over towards where it lies when closed.

        :param episode: The episode the task is performed in.
        :param joint_name: The name RoboCasa gives the lid's hinge.
        :param tilt: How far the hand leans back towards the robot, in radians.
        :param attempt: How often it was tried before, which chooses the stand.
        """
        lid = episode.joints.part_moved_by(joint_name).root
        box = episode.bounds.of_body(lid)
        kettle = episode.bounds.of_branch(episode.joints.connection(joint_name).parent)
        towards_closed = (kettle.lower + kettle.upper - box.lower - box.upper) / 2
        forward = episode.stands.kitchen_direction
        sideways = np.cross([0.0, 0.0, 1.0], forward)
        direction = math.copysign(1.0, towards_closed @ sideways) * sideways
        point = (box.lower + box.upper) / 2 - self.distance_behind_the_lid * direction
        point[2] = box.lower[2] + self.pushing_height_share * (
            box.upper[2] - box.lower[2]
        )
        episode.get_clear()
        stands = episode.stands.stands_facing(point)
        steps = [
            lambda: PushAcrossAction(
                arm=episode.arm,
                point=point,
                approach=math.sin(tilt) * forward
                - math.cos(tilt) * np.array([0.0, 0.0, 1.0]),
                hand_turn=math.pi / 2,
                displacement=self.pushing_distance * direction,
                room_for_the_arm=0.1,
            )
        ]
        if stands:
            stand = Pose2Dimensional.from_pose(pose=stands[attempt % len(stands)])
            steps.insert(0, lambda: StandAction(planar_goal_pose=stand))
        outcome = episode.run_steps_in_turn(steps)
        if not outcome.succeeded:
            logger.warning("Pushing the lid over failed: %s", outcome.failure)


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
