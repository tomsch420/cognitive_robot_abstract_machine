"""
Putting an object into a fixture by taking it from above and carrying it there with the
whole body, the arm above the object kept clear of what hangs over the way.
"""

from __future__ import annotations

import logging
import math
from dataclasses import dataclass, field
from datetime import timedelta

import numpy as np

from coraplex.robot_plans.actions.base import SequentialAction
from coraplex.robot_plans.mixins import HasGraspApproach, OperatesGripper
from cramph.composites import Deferred
from cramph.node import StatechartNode
from experiments.robocasa_atomic_tasks.episode import RoboCasaEpisode
from experiments.robocasa_atomic_tasks.exceptions import (
    NoGraspFromStraightAbove,
    NotPutIntoTheFixture,
)
from experiments.robocasa_atomic_tasks.geometry import BodyBounds
from experiments.robocasa_atomic_tasks.sink_actions import BackOffAction
from experiments.robocasa_atomic_tasks.skills import (
    CarryThroughFreeSpaceAction,
    LowerTheHandOntoAnObjectAction,
    LowerTheToolUntilTouchingAction,
    RaiseTheToolAction,
    ReachThroughFreeSpaceAction,
    StandAction,
)
from giskardpy.motion_statechart.tasks.gripper import MoveGripper
from krrood_spatial_math.spatial_types import Point3Dimensional
from krrood_spatial_math.spatial_types_2_dimensional import Pose2Dimensional
from semantic_digital_twin.collision_checking.collision_matrix import CollisionRule
from semantic_digital_twin.collision_checking.collision_rules import (
    AllowCollisionForEndEffector,
    AvoidCollisionBetweenGroups,
)
from semantic_digital_twin.datastructures.definitions import GripperState
from semantic_digital_twin.grasping.grasp_candidates import GraspCandidate
from semantic_digital_twin.reasoning.predicates import InsideOf
from semantic_digital_twin.robots.robot_parts import Arm
from semantic_digital_twin.semantic_annotations.mixins import IsGraspable
from semantic_digital_twin.world_description.world_entity import Body

logger = logging.getLogger(__name__)

# %% what taking an object and setting it down share


@dataclass(eq=False, repr=False, kw_only=True)
class HandlesAnObjectFromAbove(OperatesGripper, SequentialAction):
    """
    An action of a gripper held over an object, which it may touch along with everything
    around the object.
    """

    arm: Arm
    """
    The arm whose gripper handles the object.
    """

    room_for_the_arm: float = 0.3
    """
    How far below every obstacle the tool frame and the object are led, in metres: the
    room the arm above them needs.
    """

    surroundings_buffer: float = 0.016
    """
    How far the whole robot keeps from everything else, in metres, small enough to reach
    an object right beside a cabinet or an appliance.
    """

    def create_temporary_collision_rules(self) -> list[CollisionRule]:
        """
        :return: The distance the robot keeps from everything else, and an allowance for
            the gripper to touch what it handles and what is around it.
        """
        robot = set(self.robot.bodies)
        return [
            AvoidCollisionBetweenGroups(
                body_group_a=list(self.robot.bodies_with_collision),
                body_group_b=[
                    body
                    for body in self.world.bodies_with_collision
                    if body not in robot
                ],
                buffer_zone_distance=self.surroundings_buffer,
                violated_distance=0.0,
            ),
            AllowCollisionForEndEffector(end_effector=self.arm.end_effector),
        ]

    def open_the_gripper(self) -> StatechartNode:
        """
        :return: A new step opening the gripper.
        """
        return self.gripper_goal_type.create_gripper_goal(
            configuration=self.arm.end_effector.default_configuration(
                state_type=GripperState.OPEN
            )
        )


# %% taking an object from above


@dataclass(eq=False, repr=False, kw_only=True)
class TakeFromStraightAboveAction(HasGraspApproach, HandlesAnObjectFromAbove):
    """
    Opens the gripper above an object, lowers it until the palm touches the object or
    the fingers what the object lies on, closes it across the object and lifts the
    object.
    """

    grasp: GraspCandidate
    """
    A grasp coming down onto the object from straight above.
    """

    object_width: float
    """
    How wide the object is between the fingers, in metres.
    """

    surfaces: list[Body]
    """
    The bodies the object may lie on.
    """

    approach_clearance: float = 0.02
    """
    Differs from :attr:`HasGraspApproach.approach_clearance` in leaving the
    gripper just above the object, from where the palm is lowered onto it.
    """

    lowering_distance: float = 0.25
    """
    How far the tool frame goes down at most before something touches, in metres.
    """

    finger_gap_above_the_surface: float = 0.005
    """
    How far the hand rises again before the fingers close, in metres.
    """

    squeeze: float = 0.002
    """
    How far past the object's width each finger is sent as it closes, in metres.
    """

    time_pressing: timedelta = timedelta(seconds=0.3)
    """
    How long the fingers stand still on the object until they count as closed.
    """

    lift_height: float = 0.04
    """
    How far the object is lifted straight up once the gripper closed on it, in metres,
    little enough to stay below a cabinet above it.
    """

    lift_velocity: float = 0.05
    """
    How fast the object is lifted, in m/s, slow enough to stay between the fingers.
    """

    path_clearance: float = 0.03
    """
    How far the way to above the object keeps the tool frame from everything else, in
    metres.
    """

    def create_steps(self) -> list[StatechartNode]:
        gripper = self.arm.end_effector
        bodies_of_each_finger = [
            set(finger.bodies_with_collision) for finger in gripper.fingers
        ]
        palm = set.intersection(*bodies_of_each_finger)
        fingers = set.union(*bodies_of_each_finger) - palm
        return [
            self.open_the_gripper(),
            Deferred(
                name="reach above the object",
                task=ReachThroughFreeSpaceAction(
                    goal=self.grasp_pose_sequence(
                        reference_T_grasp=self.grasp.grasp_pose,
                        end_effector=gripper,
                        grasp_candidate=self.grasp,
                    ).pre_grasp,
                    arm=self.arm,
                    clearance=self.path_clearance,
                    room_below_obstacles=self.room_for_the_arm,
                ),
            ),
            Deferred(
                name="bring the hand onto the object",
                task=LowerTheHandOntoAnObjectAction(
                    arm=self.arm,
                    bodies=list(palm),
                    others=[self.grasp.graspable.root],
                    fingers=list(fingers),
                    surfaces=self.surfaces,
                    distance=self.lowering_distance,
                ),
            ),
            Deferred(
                name="take the fingers off the surface",
                task=RaiseTheToolAction(
                    arm=self.arm, height=self.finger_gap_above_the_surface
                ),
            ),
            MoveGripper(
                two_finger_gripper=gripper,
                width=self.object_width - 2 * self.squeeze,
                finger_stall_minimum_time=self.time_pressing.total_seconds(),
                tolerate_finger_stall=True,
            ),
            Deferred(
                name="lift the object",
                task=RaiseTheToolAction(
                    arm=self.arm,
                    height=self.lift_height,
                    linear_velocity=self.lift_velocity,
                ),
            ),
        ]


# %% setting an object down in a fixture


@dataclass(eq=False, repr=False, kw_only=True)
class SetDownInAFixtureAction(HandlesAnObjectFromAbove):
    """
    Carries the object the gripper holds with the whole body to above a spot inside a
    fixture, lowers it there with the arm alone until it or the hand touches the
    fixture, lets go of it and backs away.
    """

    held: Body
    """
    The object the gripper holds.
    """

    spot: Point3Dimensional
    """
    Where the middle of the object's underside is to come to lie.
    """

    fixture_bodies: list[Body]
    """
    The bodies of the fixture, which the object is set down on.
    """

    hover_height: float = 0.04
    """
    How far above its spot the carry with the whole body leaves the object, in metres.
    """

    lowering_distance: float = 0.1
    """
    How far the object is lowered below its spot at most, in metres; it drops from there
    where it touches nothing yet, so that the arm stays above the rim of the fixture.
    """

    spot_tolerance: float = 0.015
    """
    How far from above its spot the carry may leave the object, in metres, for an arm
    that what hangs above the fixture keeps from coming closer.
    """

    retreat_height: float = 0.25
    """
    How far the tool frame rises once it let go of the object, in metres.
    """

    back_off_distance: float = 0.3
    """
    How far the base backs off at the end, in metres.
    """

    def create_steps(self) -> list[StatechartNode]:
        return [
            Deferred(
                name="carry the object above its spot",
                task=CarryThroughFreeSpaceAction(
                    arm=self.arm,
                    carried=self.held,
                    goal=self.middle_of_the_object_above_the_spot(self.hover_height),
                    room_below_obstacles=self.room_for_the_arm,
                    position_threshold=self.spot_tolerance,
                ),
            ),
            Deferred(
                name="bring the object onto its spot",
                task=CarryThroughFreeSpaceAction(
                    arm=self.arm,
                    carried=self.held,
                    goal=self.middle_of_the_object_above_the_spot(0.0),
                    hold_base=True,
                    position_threshold=self.spot_tolerance,
                ),
            ),
            Deferred(
                name="set the object down",
                task=LowerTheToolUntilTouchingAction(
                    arm=self.arm,
                    bodies=[
                        self.held,
                        *self.arm.end_effector.bodies_with_collision,
                    ],
                    others=self.fixture_bodies,
                    distance=self.lowering_distance,
                    must_touch=False,
                    hold_base=True,
                ),
            ),
            self.open_the_gripper(),
            Deferred(
                name="rise off the object",
                task=RaiseTheToolAction(
                    arm=self.arm, height=self.retreat_height, hold_base=True
                ),
            ),
            Deferred(
                name="back off",
                task=BackOffAction(distance=self.back_off_distance),
            ),
        ]

    def middle_of_the_object_above_the_spot(self, height: float) -> Point3Dimensional:
        """
        :param height: How far above the spot the object's underside is to be, in
            metres.
        :return: Where the middle of the box bounding the object then lies.
        """
        bounds = BodyBounds(world=self.world).of_body(self.held)
        half_height = (bounds.upper[2] - bounds.lower[2]) / 2
        spot = self.world.transform(
            spatial_object=self.spot, target_frame=self.world.root
        ).to_np()[:3]
        return Point3Dimensional(
            *(spot + np.array([0.0, 0.0, half_height + height])),
            reference_frame=self.world.root,
        )


# %% putting an object into a fixture


@dataclass(kw_only=True)
class PutIntoAFixtureFromAbove:
    """
    Puts an object into a fixture of a physically simulated episode, taking it again, by
    another grasp and from another stand, as long as it does not lie in the fixture.

    Each step is a plan of its own, planned from the world as the step before left it.
    """

    episode: RoboCasaEpisode
    """
    The episode, physically simulated.
    """

    graspable: IsGraspable
    """
    The object.
    """

    fixture: Body
    """
    The body of the fixture the object is to lie in.
    """

    fixture_bodies: list[Body]
    """
    The bodies of the fixture, which the object is set down on.
    """

    spot: Point3Dimensional
    """
    Where the middle of the object's underside is to come to lie.
    """

    finger_force: float = 20.0
    """
    How hard each finger presses at most from now on, in newtons: enough for what lies
    on a counter, and little enough neither to sink into it nor to knock it away.
    """

    maximum_number_of_attempts: int = 5
    """
    How often the robot takes the object or sets it down before giving up.
    """

    holding_reach: float = 0.01
    """
    How far from the tool frame a lifted object may be and still count as held, in
    metres.
    """

    withdrawal_height: float = 0.15
    """
    How far the hand rises after a failed attempt, in metres.
    """

    back_off_distance: float = 0.3
    """
    How far the base backs off after a failed attempt, in metres.
    """

    least_rise: float = 0.01
    """
    How far above where it lay before it was taken an object hangs at least if it is
    held, in metres.
    """

    _underside_before_taking: float = field(default=math.inf, init=False, repr=False)
    """
    How high the underside of the object was when it was last about to be taken, in
    metres; infinite before that.
    """

    def perform(self) -> None:
        """
        Put the object into the fixture.

        :raises NoGraspFromStraightAbove: If the object fits between the fingers
            nowhere.
        :raises NotPutIntoTheFixture: If it does not lie in the fixture after the last
            attempt.
        """
        self.episode.limit_finger_force(force=self.finger_force)
        for attempt in range(self.maximum_number_of_attempts):
            if not self.object_is_held:
                self.take_the_object(attempt=attempt)
            if self.object_is_held:
                self.set_the_object_down()
            if self.object_lies_in_the_fixture:
                return
            logger.warning(
                "%s is not in the fixture after attempt %d",
                self.graspable.root.name,
                attempt + 1,
            )
        raise NotPutIntoTheFixture(
            object_name=self.graspable.root.name.name,
            fixture_name=self.fixture.name.name,
            number_of_attempts=self.maximum_number_of_attempts,
        )

    @property
    def object_is_held(self) -> bool:
        """
        Whether the object hangs in the gripper, off what it lay on.
        """
        underside = self.episode.bounds.of_branch(self.graspable.root).lower[2]
        return self.episode.holds(self.graspable, reach=self.holding_reach) and bool(
            underside > self._underside_before_taking + self.least_rise
        )

    @property
    def object_lies_in_the_fixture(self) -> bool:
        """
        Whether the object came to rest inside the fixture, the gripper off it.
        """
        self.episode.let_physics_run()
        return (
            not self.object_is_held
            and InsideOf(body=self.graspable.root, other=self.fixture)()
        )

    def take_the_object(self, *, attempt: int) -> None:
        """
        Stand in front of the object and take it, rising off it where that fails.

        :param attempt: How often the object was tried before, which chooses the grasp
            and the stand among those found.
        :raises NoGraspFromStraightAbove: If the object fits between the fingers
            nowhere.
        """
        episode = self.episode
        held = self.graspable.root
        grasps = episode.grasps.from_straight_above_where_narrow(
            graspable=self.graspable,
            opening=episode.arm.end_effector.separation_when_open,
        )
        if not grasps:
            raise NoGraspFromStraightAbove(object_name=held.name.name)
        measured = grasps[attempt % len(grasps)]
        self._underside_before_taking = episode.bounds.of_branch(held).lower[2]
        episode.get_clear()
        stands = episode.stands.stands_facing(episode.bounds.center_of(held))
        surfaces = episode.fixtures.bodies_near(
            episode.bounds.of_branch(held), margin=episode.handling_margin
        )
        outcome = episode.run_steps_in_turn(
            [
                lambda: StandAction(
                    planar_goal_pose=Pose2Dimensional.from_pose(
                        pose=stands[attempt % len(stands)]
                    )
                ),
                lambda: TakeFromStraightAboveAction(
                    arm=episode.arm,
                    grasp=measured.grasp,
                    object_width=measured.object_width,
                    surfaces=surfaces,
                ),
            ]
        )
        if outcome.succeeded:
            return
        logger.warning("Taking the object failed: %s", outcome.failure)
        episode.run_steps_in_turn(
            [
                lambda: RaiseTheToolAction(
                    arm=episode.arm, height=self.withdrawal_height, hold_base=True
                ),
                lambda: BackOffAction(distance=self.back_off_distance),
            ]
        )

    def set_the_object_down(self) -> None:
        """
        Carry the held object into the fixture and let go of it.
        """
        outcome = self.episode.run(
            [
                SetDownInAFixtureAction(
                    arm=self.episode.arm,
                    held=self.graspable.root,
                    spot=self.spot,
                    fixture_bodies=self.fixture_bodies,
                )
            ]
        )
        if not outcome.succeeded:
            logger.warning("Setting the object down failed: %s", outcome.failure)
