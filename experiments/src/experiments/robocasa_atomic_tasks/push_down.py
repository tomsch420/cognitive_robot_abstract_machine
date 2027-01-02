"""
Pushing a part of a fixture that gives way downwards, such as a toaster's lever, by
setting the closed fingertips on top of it and lowering the hand.
"""

from __future__ import annotations

import logging
import math
from dataclasses import dataclass

import numpy as np

from cramph.composites import Deferred
from cramph.node import StatechartNode
from experiments.robocasa_atomic_tasks.episode import RoboCasaEpisode
from experiments.robocasa_atomic_tasks.exceptions import PartNotPushedDown
from experiments.robocasa_atomic_tasks.from_above import (
    HandlesAnObjectFromAbove,
    WithdrawFromAboveAction,
)
from experiments.robocasa_atomic_tasks.sink_actions import BackOffAction
from experiments.robocasa_atomic_tasks.skills import (
    PlacesFingertips,
    RaiseTheToolAsFarAsPossibleAction,
    ReachThroughFreeSpaceAction,
    StandAction,
)
from krrood_spatial_math.spatial_types_2_dimensional import Pose2Dimensional
from semantic_digital_twin.world_description.connections import ActiveConnection1DOF

logger = logging.getLogger(__name__)

# %% setting the fingertips on a part and lowering them


@dataclass(eq=False, repr=False, kw_only=True)
class PushDownAction(PlacesFingertips, HandlesAnObjectFromAbove):
    """
    Closes the gripper, brings the fingertips over a point and lowers them straight down
    until something holds them up; the fingertips stay there.
    """

    distance: float
    """
    How far below the point the fingertips are lowered at most, in metres.
    """

    height_above_the_point: float = 0.04
    """
    How far above the point the fingertips wait before they are lowered, in metres.
    """

    lowering_speed: float = 0.03
    """
    How fast they are lowered, in m/s.
    """

    path_clearance: float = 0.03
    """
    How far the way to above the point keeps the tool frame from everything else, in
    metres.
    """

    def create_steps(self) -> list[StatechartNode]:
        above = PlacesFingertips(
            point=self.point + np.array([0.0, 0.0, self.height_above_the_point]),
            approach=self.approach,
            arm=self.arm,
            hand_turn=self.hand_turn,
        ).fingertips_goal(0.0)
        return [
            self.open_the_gripper(width=0.0),
            Deferred(
                name="reach above the part",
                task=ReachThroughFreeSpaceAction(
                    goal=above,
                    arm=self.arm,
                    clearance=self.path_clearance,
                    surroundings_buffer=self.surroundings_buffer,
                    surroundings_touch_tolerance=self.surroundings_touch_tolerance,
                    room_below_obstacles=self.room_for_the_arm,
                ),
            ),
            Deferred(
                name="push the part down",
                task=RaiseTheToolAsFarAsPossibleAction(
                    arm=self.arm,
                    height=-(self.height_above_the_point + self.distance),
                    linear_velocity=self.lowering_speed,
                    hold_base=True,
                ),
            ),
        ]


# %% pushing a part down


@dataclass(kw_only=True)
class PushDown:
    """
    Pushes a part of a fixture of a physically simulated episode down to a position of
    the joint it hangs from, from another stand and with the hand leaning differently as
    long as it does not get there.
    """

    episode: RoboCasaEpisode
    """
    The episode, physically simulated.
    """

    joint_name: str
    """
    The name RoboCasa gives the joint.
    """

    goal_position: float
    """
    The position the joint is pushed to, as the world states it.
    """

    tilts: tuple[float, ...] = (math.pi / 4, math.pi / 3, 5 * math.pi / 12)
    """
    How far the hand leans back towards the robot in one attempt after another, in
    radians, starting over after the last.
    """

    hand_turn: float = math.pi / 2
    """
    How far the hand is turned about its approach, in radians; a quarter turn puts the
    closed fingers behind each other, as narrow as the part.
    """

    depth_on_the_part: float = 0.01
    """
    How far behind the front of the part the fingertips are set on it at most, in
    metres.
    """

    maximum_number_of_attempts: int = 6
    """
    How often the part is pushed before giving up.
    """

    goal_share: float = 0.95
    """
    Which share of the way to the goal the joint has to go.
    """

    overshoot: float = 0.01
    """
    How far beyond the goal the fingertips are sent, in metres.
    """

    withdrawal_height: float = 0.1
    """
    How far the hand rises off the part, in metres.
    """

    back_off_distance: float = 0.3
    """
    How far the base backs off after every attempt, in metres.
    """

    @property
    def joint(self) -> ActiveConnection1DOF:
        """
        The joint the part hangs from.
        """
        return self.episode.joints.connection(self.joint_name)

    def perform(self) -> None:
        """
        Push the part down, let RoboCasa's fixtures take notice, and withdraw.

        :raises PartNotPushedDown: If the joint did not get there in any attempt.
        """
        start = self.joint.position
        needed = self.goal_share * abs(self.goal_position - start)
        for attempt in range(self.maximum_number_of_attempts):
            self.push_once(attempt=attempt)
            pushed = abs(self.joint.position - start)
            logger.info("%s was pushed by %.4f", self.joint_name, pushed)
            self.episode.judge.update_fixture_states()
            self.withdraw()
            if pushed >= needed:
                return
        raise PartNotPushedDown(
            joint_name=self.joint_name,
            number_of_attempts=self.maximum_number_of_attempts,
        )

    def push_once(self, *, attempt: int) -> None:
        """
        Stand in front of the part and push it down.

        :param attempt: How often it was tried before, which chooses stand and tilt.
        """
        episode = self.episode
        episode.get_clear()
        part = episode.joints.part_moved_by(self.joint_name).root
        box = episode.bounds.of_body(part)
        forward = episode.stands.kitchen_direction
        half_depth = float(np.abs(forward) @ (box.upper - box.lower)) / 2
        point = (box.lower + box.upper) / 2 - forward * max(
            0.0, half_depth - self.depth_on_the_part
        )
        height = float(box.upper[2] - box.lower[2])
        point[2] = box.upper[2]
        tilt = self.tilts[attempt % len(self.tilts)]
        travel_left = abs(self.goal_position - self.joint.position)
        stands = episode.stands.stands_facing(point)
        steps = [
            lambda: PushDownAction(
                arm=episode.arm,
                point=point,
                approach=math.sin(tilt) * forward
                - math.cos(tilt) * np.array([0.0, 0.0, 1.0]),
                hand_turn=self.hand_turn,
                distance=height + travel_left + self.overshoot,
                room_for_the_arm=0.1,
            )
        ]
        if stands:
            stand = Pose2Dimensional.from_pose(pose=stands[attempt % len(stands)])
            steps.insert(0, lambda: StandAction(planar_goal_pose=stand))
        outcome = episode.run_steps_in_turn(steps)
        if not outcome.succeeded:
            logger.warning("Pushing %s failed: %s", self.joint_name, outcome.failure)

    def withdraw(self) -> None:
        """
        Raise the hand off the part, back the base off and park the arms.
        """
        episode = self.episode
        for step in (
            WithdrawFromAboveAction(arm=episode.arm, height=self.withdrawal_height),
            BackOffAction(distance=self.back_off_distance),
            episode.create_parking_step(),
        ):
            episode.run([step])
