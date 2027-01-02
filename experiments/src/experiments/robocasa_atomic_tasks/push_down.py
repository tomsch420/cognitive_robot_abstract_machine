"""
Pushing a part of a fixture that gives way downwards, such as a toaster's lever, by
setting the closed fingertips on top of it and lowering the hand.
"""

from __future__ import annotations

import logging
import math
from dataclasses import dataclass, field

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
    MoveTheToolInAStraightLineAction,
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

    distance_slid_in: float = 0.0
    """
    How far before the waiting point, against the approach, the fingertips go first to
    be slid straight in from there, in metres, such as below a handle.
    """

    def create_steps(self) -> list[StatechartNode]:
        above_the_point = PlacesFingertips(
            point=self.point + np.array([0.0, 0.0, self.height_above_the_point]),
            approach=self.approach,
            arm=self.arm,
            hand_turn=self.hand_turn,
        )
        sliding_in = Deferred(
            name="slide in above the part",
            task=MoveTheToolInAStraightLineAction(
                arm=self.arm,
                target_pose=above_the_point.fingertips_goal(0.0),
                cruise_linear_velocity=self.lowering_speed,
                hold_base=False,
            ),
        )
        return [
            self.open_the_gripper(width=0.0),
            Deferred(
                name="reach above the part",
                task=ReachThroughFreeSpaceAction(
                    goal=above_the_point.fingertips_goal(self.distance_slid_in),
                    arm=self.arm,
                    clearance=self.path_clearance,
                    surroundings_buffer=self.surroundings_buffer,
                    surroundings_touch_tolerance=self.surroundings_touch_tolerance,
                    room_below_obstacles=self.room_for_the_arm,
                ),
            ),
            *([sliding_in] if self.distance_slid_in > 0.0 else []),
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


@dataclass(eq=False, repr=False, kw_only=True)
class PushAcrossAction(PlacesFingertips, HandlesAnObjectFromAbove):
    """
    Closes the gripper, brings the fingertips to a point beside a part and moves them in
    a straight line across it, pushing the part over; the fingertips stay there.
    """

    displacement: np.ndarray
    """
    How far the fingertips move from the point, in metres, in the world's root frame.
    """

    approach_at_the_end: np.ndarray | None = None
    """
    Where the hand points to at the end of the push, in the world's root frame, turning
    there on the way; ``None`` keeps it pointing along the approach.
    """

    pushing_speed: float = 0.05
    """
    How fast they move, in m/s.
    """

    path_clearance: float = 0.02
    """
    How far the way to the point keeps the tool frame from everything else, in metres.
    """

    def create_steps(self) -> list[StatechartNode]:
        across = PlacesFingertips(
            point=self.point + self.displacement,
            approach=(
                self.approach
                if self.approach_at_the_end is None
                else self.approach_at_the_end
            ),
            arm=self.arm,
            hand_turn=self.hand_turn,
        ).fingertips_goal(0.0)
        return [
            self.open_the_gripper(width=0.0),
            Deferred(
                name="reach beside the part",
                task=ReachThroughFreeSpaceAction(
                    goal=self.fingertips_goal(0.0),
                    arm=self.arm,
                    clearance=self.path_clearance,
                    surroundings_buffer=self.surroundings_buffer,
                    surroundings_touch_tolerance=self.surroundings_touch_tolerance,
                    room_below_obstacles=self.room_for_the_arm,
                ),
            ),
            Deferred(
                name="push the part over",
                task=MoveTheToolInAStraightLineAction(
                    arm=self.arm,
                    target_pose=across,
                    cruise_linear_velocity=self.pushing_speed,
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

    beside_the_center: np.ndarray = field(default_factory=lambda: np.zeros(3))
    """
    How far from the middle of the part the fingertips are set on it, in metres, in the
    world's root frame, such as away from something standing beside it.
    """

    level_direction: np.ndarray | None = None
    """
    The level direction, of unit length, the leaning hand points to, in the world's root
    frame; ``None`` for the one the robot faces the kitchen in.
    """

    height_above_the_part: float = 0.04
    """
    See :attr:`PushDownAction.height_above_the_point`.
    """

    distance_slid_in: float = 0.0
    """
    See :attr:`PushDownAction.distance_slid_in`.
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

    _position_at_first: float = field(init=False, repr=False)
    """
    The position of the joint before anything pushed it.
    """

    @property
    def joint(self) -> ActiveConnection1DOF:
        """
        The joint the part hangs from.
        """
        return self.episode.joints.connection(self.joint_name)

    def __post_init__(self):
        self._position_at_first = self.joint.position

    @property
    def is_down(self) -> bool:
        """
        Whether the joint went :attr:`goal_share` of the way from where it was at first
        to the goal.
        """
        way = abs(self.goal_position - self._position_at_first)
        return (
            abs(self.joint.position - self._position_at_first) >= self.goal_share * way
        )

    def perform(self) -> None:
        """
        Push the part down unless it is down already, let RoboCasa's fixtures take
        notice, and withdraw.

        :raises PartNotPushedDown: If the joint did not get there in any attempt.
        """
        if self.is_down:
            self.episode.judge.update_fixture_states()
            return
        for attempt in range(self.maximum_number_of_attempts):
            self.push_once(attempt=attempt)
            is_down = self.is_down
            logger.info("%s is at %.4f", self.joint_name, self.joint.position)
            self.episode.judge.update_fixture_states()
            self.withdraw()
            if is_down:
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
        point = point + self.beside_the_center
        tilt = self.tilts[attempt % len(self.tilts)]
        travel_left = abs(self.goal_position - self.joint.position)
        level = forward if self.level_direction is None else self.level_direction
        stands = episode.stands.stands_facing(point)
        steps = [
            lambda: PushDownAction(
                arm=episode.arm,
                point=point,
                approach=math.sin(tilt) * level
                - math.cos(tilt) * np.array([0.0, 0.0, 1.0]),
                hand_turn=self.hand_turn,
                distance=height + travel_left + self.overshoot,
                room_for_the_arm=0.1,
                height_above_the_point=self.height_above_the_part,
                distance_slid_in=self.distance_slid_in,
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


# %% pushing an upright part over and down


@dataclass(kw_only=True)
class PushOverAndDown:
    """
    Shuts an upright part that hangs from a level hinge, such as the open lid of a
    kettle, by pushing it over from behind and then down.
    """

    pushing_down: PushDown
    """
    How the part is pushed down once it is over.
    """

    steep_from: float = 0.8
    """
    How far from its goal the joint stands from which on the part is pushed over before
    it is pushed down, in radians.
    """

    pushing_height_share: float = 0.5
    """
    At which share of the height of the upright part the fingertips push it over.
    """

    distance_behind_the_part: float = 0.035
    """
    How far behind the middle of the upright part the fingertips start, in metres.
    """

    pushing_distance: float = 0.12
    """
    How far the fingertips move to push the part over, in metres.
    """

    tilts: tuple[float, ...] = (math.pi / 3, math.pi / 4, 5 * math.pi / 12)
    """
    How far the hand leans back towards the robot in one attempt after another, in
    radians.
    """

    def perform(self) -> None:
        """
        Push the part over as long as it stands steeply, then down.

        :raises PartNotPushedDown: If the joint did not get there.
        """
        for attempt, tilt in enumerate(self.tilts):
            way_left = abs(
                self.pushing_down.joint.position - self.pushing_down.goal_position
            )
            if way_left < self.steep_from:
                break
            self.push_over(tilt=tilt, attempt=attempt)
            self.pushing_down.withdraw()
        self.pushing_down.perform()

    def push_over(self, *, tilt: float, attempt: int) -> None:
        """
        Push the upright part over towards where it lies when shut.

        :param tilt: How far the hand leans back towards the robot, in radians.
        :param attempt: How often it was tried before, which chooses the stand.
        """
        episode = self.pushing_down.episode
        joint_name = self.pushing_down.joint_name
        box = episode.bounds.of_body(episode.joints.part_moved_by(joint_name).root)
        fixture = episode.bounds.of_branch(self.pushing_down.joint.parent)
        towards_shut = (fixture.lower + fixture.upper - box.lower - box.upper) / 2
        forward = episode.stands.kitchen_direction
        sideways = np.cross([0.0, 0.0, 1.0], forward)
        direction = math.copysign(1.0, towards_shut @ sideways) * sideways
        point = (box.lower + box.upper) / 2 - self.distance_behind_the_part * direction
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
            logger.warning("Pushing %s over failed: %s", joint_name, outcome.failure)


# %% pushing a part level across


@dataclass(kw_only=True)
class PushInFromAbove:
    """
    Pushes a part that slides level out of a fixture of a physically simulated episode
    back in, by fingertips let down from above in front of it, from another stand and
    with the hand leaning differently as long as it does not get there.
    """

    episode: RoboCasaEpisode
    """
    The episode, physically simulated.
    """

    joint_name: str
    """
    The name RoboCasa gives the joint the part slides along.
    """

    goal_position: float
    """
    The position the joint is pushed to, as the world states it.
    """

    tilts: tuple[float, ...] = (math.pi / 18, math.pi / 4, math.pi / 6)
    """
    How far the hand leans back towards the robot in one attempt after another, in
    radians, starting over after the last.
    """

    tilt_at_the_end: float = math.pi / 4
    """
    How far the hand leans back at least once the part is in, in radians, for the arm to
    stay out from under what hangs over the fixture.
    """

    depth_below_the_top: float = 0.02
    """
    How far below the top of the part the fingertips push it, in metres.
    """

    distance_in_front: float = 0.035
    """
    How far in front of the part the fingertips are let down, in metres.
    """

    tolerance: float = 0.01
    """
    How close to the goal the joint has to come.
    """

    maximum_number_of_attempts: int = 6
    """
    How often the part is pushed before giving up.
    """

    withdrawal_height: float = 0.15
    """
    How far the hand rises after every push, in metres.
    """

    back_off_distance: float = 0.3
    """
    How far the base backs off after every push, in metres.
    """

    @property
    def way_left(self) -> float:
        """
        How far the joint is from its goal.
        """
        return abs(
            self.goal_position
            - self.episode.joints.connection(self.joint_name).position
        )

    def perform(self) -> None:
        """
        Push the part in and withdraw.

        :raises PartNotPushedDown: If the joint did not get there in any attempt.
        """
        episode = self.episode
        for attempt in range(self.maximum_number_of_attempts):
            self.push_once(attempt=attempt)
            logger.info("%s is %.4f short", self.joint_name, self.way_left)
            for step in (
                WithdrawFromAboveAction(arm=episode.arm, height=self.withdrawal_height),
                BackOffAction(distance=self.back_off_distance),
                episode.create_parking_step(),
            ):
                episode.run([step])
            if self.way_left <= self.tolerance:
                return
        raise PartNotPushedDown(
            joint_name=self.joint_name,
            number_of_attempts=self.maximum_number_of_attempts,
        )

    def push_once(self, *, attempt: int) -> None:
        """
        Stand in front of the part and push it once.

        :param attempt: How often it was tried before, which chooses stand and tilt.
        """
        episode = self.episode
        episode.get_clear()
        box = episode.bounds.of_body(episode.joints.part_moved_by(self.joint_name).root)
        forward = episode.stands.kitchen_direction
        half_depth = float(np.abs(forward) @ (box.upper - box.lower)) / 2
        point = (box.lower + box.upper) / 2 - forward * (
            half_depth + self.distance_in_front
        )
        point[2] = box.upper[2] - self.depth_below_the_top
        upwards = np.array([0.0, 0.0, 1.0])
        tilt = self.tilts[attempt % len(self.tilts)]
        tilt_at_the_end = max(tilt, self.tilt_at_the_end)
        displacement = (self.way_left + self.distance_in_front) * forward
        stands = episode.stands.stands_facing(point)
        steps = [
            lambda: PushAcrossAction(
                arm=episode.arm,
                point=point,
                approach=math.sin(tilt) * forward - math.cos(tilt) * upwards,
                approach_at_the_end=math.sin(tilt_at_the_end) * forward
                - math.cos(tilt_at_the_end) * upwards,
                displacement=displacement,
                room_for_the_arm=0.1,
            )
        ]
        if stands:
            stand = Pose2Dimensional.from_pose(pose=stands[attempt % len(stands)])
            steps.insert(0, lambda: StandAction(planar_goal_pose=stand))
        outcome = episode.run_steps_in_turn(steps)
        if not outcome.succeeded:
            logger.warning("Pushing %s failed: %s", self.joint_name, outcome.failure)
