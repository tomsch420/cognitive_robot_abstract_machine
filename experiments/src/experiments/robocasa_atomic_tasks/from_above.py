"""
Moving an object by taking it from above and carrying it with the whole body to a
destination open to above, the arm kept clear of what hangs over the way.
"""

from __future__ import annotations

import itertools
import logging
import math
from dataclasses import dataclass, field
from datetime import timedelta

import numpy as np
from scipy.spatial.transform import Rotation
from typing_extensions import TYPE_CHECKING, Callable

from coraplex.robot_plans.actions.base import GoalAction, SequentialAction
from coraplex.robot_plans.mixins import HasGraspApproach, OperatesGripper
from cramph.composites import Deferred
from cramph.node import StatechartNode
from experiments.robocasa_atomic_tasks.episode import RoboCasaEpisode
from experiments.robocasa_atomic_tasks.exceptions import (
    NoGraspFromStraightAbove,
    NoPlacementSpot,
    NotAtItsDestination,
)
from experiments.robocasa_atomic_tasks.geometry import BodyBounds
from experiments.robocasa_atomic_tasks.grasps import MeasuredGrasp
from experiments.robocasa_atomic_tasks.sink_actions import BackOffAction
from experiments.robocasa_atomic_tasks.skills import (
    BodyContacts,
    CarryThroughFreeSpaceAction,
    HoldsBase,
    LowerTheHandOntoAnObjectAction,
    LowerTheToolUntilTouchingAction,
    RaiseTheToolAction,
    RaiseTheToolAsFarAsPossibleAction,
    ReachThroughFreeSpaceAction,
    StandAction,
)
from giskardpy.motion_statechart.tasks.gripper import MoveGripper
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix3Dimensional,
    Point3Dimensional,
    Pose3Dimensional,
)
from krrood_spatial_math.spatial_types_2_dimensional import Pose2Dimensional
from semantic_digital_twin.collision_checking.collision_matrix import CollisionRule
from semantic_digital_twin.collision_checking.collision_rules import (
    AllowCollisionForEndEffector,
    AvoidCollisionBetweenGroups,
)
from semantic_digital_twin.grasping.grasp_candidates import GraspCandidate
from semantic_digital_twin.robots.robot_parts import Arm
from semantic_digital_twin.semantic_annotations.mixins import IsGraspable
from semantic_digital_twin.world_description.geometry import CoordinateBounds
from semantic_digital_twin.world_description.world_entity import Body

if TYPE_CHECKING:
    from robocasa.models.fixtures import Counter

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

    surroundings_touch_tolerance: float = 0.008
    """
    How deep the robot may brush everything else before the action counts as colliding,
    in metres.
    """

    finger_velocity: float = 0.01
    """
    How fast each finger opens at most, in m/s, no faster than the limited force moves
    it, so that it stops where it is sent instead of running on.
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
                violated_distance=-self.surroundings_touch_tolerance,
            ),
            AllowCollisionForEndEffector(end_effector=self.arm.end_effector),
        ]

    def open_the_gripper(self, *, width: float) -> StatechartNode:
        """
        :param width: How far apart the fingertips are to stand, in metres, at most as
            far as the gripper opens.
        :return: A new step opening the gripper, as far as what is around it lets it.
        """
        gripper = self.arm.end_effector
        return MoveGripper(
            two_finger_gripper=gripper,
            width=min(width, gripper.separation_when_open),
            max_joint_velocity=self.finger_velocity,
            tolerate_finger_stall=True,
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

    surface_height: float
    """
    How high the object lies, in metres.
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

    room_beside_the_object: float = 0.02
    """
    How much wider than the object the gripper opens, in metres, little enough to reach
    into the bowl the object lies in.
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

    sufficient_distance: float = 0.05
    """
    How close to its waiting pose above the object the tool frame has to come, in
    metres, where the arm cannot get there entirely.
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
            self.open_the_gripper(
                width=self.object_width + self.room_beside_the_object
            ),
            Deferred(
                name="reach above the object",
                task=ReachThroughFreeSpaceAction(
                    goal=self.pose_straight_above_the_grasp(),
                    arm=self.arm,
                    clearance=self.path_clearance,
                    room_below_obstacles=self.room_for_the_arm,
                    sufficient_distance=self.sufficient_distance,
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
                    surface_height=self.surface_height,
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
                task=RaiseTheToolAsFarAsPossibleAction(
                    arm=self.arm,
                    height=self.lift_height,
                    linear_velocity=self.lift_velocity,
                ),
            ),
        ]

    def pose_straight_above_the_grasp(self) -> Pose3Dimensional:
        """
        :return: Where the tool frame waits before the hand is lowered onto the object,
            as far above the grasp as the hand, however it leans, needs to be clear of
            the object.
        """
        goals = self.grasp_pose_sequence(
            reference_T_grasp=self.grasp.grasp_pose,
            end_effector=self.arm.end_effector,
            grasp_candidate=self.grasp,
        )
        root_T_grasp, root_T_pre_grasp = (
            self.world.transform(
                spatial_object=pose, target_frame=self.world.root
            ).to_np()
            for pose in (goals.grasp, goals.pre_grasp)
        )
        root_T_waiting = root_T_grasp.copy()
        root_T_waiting[2, 3] += np.linalg.norm(
            root_T_pre_grasp[:3, 3] - root_T_grasp[:3, 3]
        )
        return HomogeneousTransformationMatrix3Dimensional(
            root_T_waiting, reference_frame=self.world.root
        ).pose


# %% turning the hand around the object it holds


@dataclass(eq=False, repr=False, kw_only=True)
class PointTheHandAction(HoldsBase, GoalAction):
    """
    Lifts the object the gripper holds and turns the hand about the middle of it, the
    shortest way, until the hand points in a direction.
    """

    arm: Arm
    """
    The arm whose gripper holds the object.
    """

    held: Body
    """
    The object the gripper holds.
    """

    direction: np.ndarray
    """
    Where the hand points to in the end, of unit length, in the world's root frame.
    """

    height: float = 0.1
    """
    How far the object is lifted meanwhile, in metres, so that it stays clear of what it
    lay on.
    """

    hold_base: bool = False
    """
    Whether the base stands still while the hand turns, even where the robot otherwise
    moves its whole body.
    """

    def create_goal(self) -> StatechartNode:
        gripper = self.arm.end_effector
        world_T_tool = gripper.tool_frame.global_pose.to_np()
        points_to = world_T_tool[:3, :3] @ gripper.approach_axis.to_np()[:3]
        turn, _ = Rotation.align_vectors([self.direction], [points_to])
        bounds = BodyBounds(world=self.world).of_body(self.held)
        middle = (bounds.lower + bounds.upper) / 2
        world_T_goal = np.eye(4)
        world_T_goal[:3, :3] = turn.as_matrix() @ world_T_tool[:3, :3]
        world_T_goal[:3, 3] = (
            middle
            + turn.apply(world_T_tool[:3, 3] - middle)
            + np.array([0.0, 0.0, self.height])
        )
        return self.tool_center_point_goal(
            target=HomogeneousTransformationMatrix3Dimensional(
                world_T_goal, reference_frame=self.world.root
            ).pose,
            arm=self.arm,
            accompanying_goals=(self.base_hold(),) if self.hold_base else (),
        )


# %% setting an object down from above


@dataclass(eq=False, repr=False, kw_only=True)
class SetDownFromAboveAction(HandlesAnObjectFromAbove):
    """
    Carries the object the gripper holds with the whole body to above a spot, lowers it
    there with the arm alone until it or the hand touches what is there, lets go of it
    and backs away.
    """

    held: Body
    """
    The object the gripper holds.
    """

    spot: Point3Dimensional
    """
    Where the middle of the object's underside is to come to lie.
    """

    destination_bodies: list[Body]
    """
    The bodies the object may be set down on.
    """

    hand_direction: np.ndarray | None = None
    """
    See :attr:`PointTheHandAction.direction`, turned to before the object is carried;
    ``None`` carries it with the hand turned as it is.
    """

    entry: np.ndarray | None = None
    """
    See :attr:`~experiments.robocasa_atomic_tasks.skills.CarryThroughFreeSpaceAction.
    entry`.
    """

    hover_height: float = 0.04
    """
    How far above its spot the carry with the whole body leaves the object, in metres.
    """

    lowering_distance: float = 0.14
    """
    How far the object is lowered at most, in metres; it drops from there where it
    touches nothing yet, so that the arm stays above the rim of what it goes into.
    """

    dropped_in: bool = False
    """
    Whether the gripper lets go of the object above its spot instead of lowering it, as
    into a glass too narrow for the fingers.
    """

    raised_first: bool = False
    """
    See :attr:`~experiments.robocasa_atomic_tasks.skills.CarryThroughFreeSpaceAction.
    raised_first`.
    """

    spot_tolerance: float = 0.015
    """
    How far from above its spot the carry may leave the object, in metres, for an arm
    that what hangs above the spot keeps from coming closer.
    """

    sufficient_distance: float = 0.045
    """
    How far from above its spot the object may stay where the arm comes no closer, in
    metres.
    """

    sufficient_angle: float = 0.2
    """
    How far the hand may stay turned away where the arm comes no closer, in radians.
    """

    room_to_let_go: float = 0.02
    """
    How much farther the gripper opens to let go of the object, in metres, little enough
    not to press against the sides of a glass.
    """

    retreat_height: float = 0.1
    """
    How far the tool frame rises once it let go of the object, in metres, little enough
    to keep the arm off a cabinet above it.
    """

    back_off_distance: float = 0.3
    """
    How far the base backs off at the end, in metres.
    """

    def create_steps(self) -> list[StatechartNode]:
        lowering = Deferred(
            name="set the object down",
            task=LowerTheToolUntilTouchingAction(
                arm=self.arm,
                bodies=[
                    self.held,
                    *self.arm.end_effector.bodies_with_collision,
                ],
                others=self.destination_bodies,
                distance=self.lowering_distance,
                must_touch=False,
                hold_base=True,
            ),
        )
        pointing = (
            []
            if self.hand_direction is None
            else [
                Deferred(
                    name="point the hand",
                    task=PointTheHandAction(
                        arm=self.arm, held=self.held, direction=self.hand_direction
                    ),
                )
            ]
        )
        return [
            *pointing,
            Deferred(
                name="carry the object above its spot",
                task=CarryThroughFreeSpaceAction(
                    arm=self.arm,
                    carried=self.held,
                    goal=self.middle_of_the_object_above_the_spot(self.hover_height),
                    room_below_obstacles=self.room_for_the_arm,
                    position_threshold=self.spot_tolerance,
                    sufficient_distance=self.sufficient_distance,
                    sufficient_angle=self.sufficient_angle,
                    raised_first=self.raised_first,
                    entry=self.entry,
                ),
            ),
            *([] if self.dropped_in else [lowering]),
            self.open_the_gripper(
                width=self.arm.end_effector.fingertips.separation + self.room_to_let_go
            ),
            Deferred(
                name="rise off the object",
                task=RaiseTheToolAsFarAsPossibleAction(
                    arm=self.arm, height=self.retreat_height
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


# %% withdrawing after a failure


@dataclass(eq=False, repr=False, kw_only=True)
class WithdrawFromAboveAction(HandlesAnObjectFromAbove):
    """
    Opens the gripper and raises the hand straight up off what it handled.
    """

    height: float
    """
    How far the tool frame rises, in metres.
    """

    def create_steps(self) -> list[StatechartNode]:
        return [
            self.open_the_gripper(width=self.arm.end_effector.separation_when_open),
            Deferred(
                name="rise off the object",
                task=RaiseTheToolAsFarAsPossibleAction(
                    arm=self.arm, height=self.height
                ),
            ),
        ]


# %% where an object goes


@dataclass(kw_only=True)
class Destination:
    """
    Where an object is to be put, as it stands now.
    """

    bodies: list[Body]
    """
    The bodies one of which the object touches once it is there.
    """

    spots: list[np.ndarray]
    """
    Where the middle of the object's underside may come to lie, best first, in the
    world's root frame.
    """

    bounds: CoordinateBounds
    """
    The box the middle of the object lies in or above once it is there.
    """

    highest_middle: float = math.inf
    """
    How high the middle of the object may lie at most once it is there, in metres, such
    as below the rim of what it is dropped into.
    """

    lowest_middle: float = -math.inf
    """
    How low the middle of the object may lie at most once it is there, in metres, such
    as above the drawer below a shelf.
    """

    avoided_bodies: list[Body] = field(default_factory=list)
    """
    The bodies the object must not lean against once it is there, such as the counter
    above a drawer.
    """

    dropped_in: bool = False
    """
    See :attr:`SetDownFromAboveAction.dropped_in`.
    """

    raised_first: bool = False
    """
    See :attr:`SetDownFromAboveAction.raised_first`.
    """

    @classmethod
    def from_counter(
        cls, *, episode: RoboCasaEpisode, counter: Counter, moved: Body
    ) -> Destination:
        """
        :param episode: The episode the object is moved in.
        :param counter: One of RoboCasa's counters.
        :param moved: The object.
        :return: The top of the counter, with its free spots nearest the robot first.
        :raises NoPlacementSpot: If the counter has no free spot.
        """
        spots = episode.placement.on_counter(
            counter, moved, near=episode.point_in_front_of_the_robot()
        )
        if not spots:
            raise NoPlacementSpot(body=moved)
        bodies = episode.fixtures.bodies_of(counter)
        boxes = [episode.bounds.of_body(body) for body in bodies]
        top = spots[0][2]
        return cls(
            bodies=bodies,
            spots=spots,
            bounds=CoordinateBounds(
                lower=np.append(np.min([box.lower[:2] for box in boxes], axis=0), top),
                upper=np.append(np.max([box.upper[:2] for box in boxes], axis=0), top),
            ),
        )

    def lies_below(self, *, object_bounds: CoordinateBounds) -> bool:
        """
        :param object_bounds: The box bounding an object.
        :return: Whether the destination lies below the middle of the object, which is
            between :attr:`lowest_middle` and :attr:`highest_middle`.
        """
        middle = (object_bounds.lower + object_bounds.upper) / 2
        return bool(
            np.all(middle[:2] >= self.bounds.lower[:2])
            and np.all(middle[:2] <= self.bounds.upper[:2])
            and self.lowest_middle <= middle[2] <= self.highest_middle
        )


# %% moving an object from above


@dataclass(kw_only=True)
class MoveFromAbove:
    """
    Moves an object of a physically simulated episode to a destination open to above,
    taking it again, by another grasp and from another stand, as long as it is not
    there.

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

    find_destination: Callable[[], Destination]
    """
    Finds where the object goes, from where everything stands at the time.
    """

    knob_height: float | None = None
    """
    How high the knob stands by which the object is taken, in metres, such as that of a
    lid too wide for the gripper; ``None`` for an object taken as a whole.
    """

    finger_reach: float = 0.035
    """
    How far the fingers reach down an object taken as a whole, in metres.
    """

    tilts: tuple[float, ...] = (0.0, math.pi / 4)
    """
    How far the hand leans back towards the robot in one attempt after another, in
    radians, starting over after the last.
    """

    lean_when_setting_down: float = 0.0
    """
    How far the hand leans back towards the robot at least when it sets the object down,
    in radians, where it has to reach in below a ceiling.
    """

    distance_of_the_entry: float = 0.0
    """
    How far in front of its spot the object is led to first, in metres, to go straight
    into an opening from there; zero leads it to its spot at once.
    """

    accepted_squareness: tuple[float, ...] = (0.85, 0.6)
    """
    How squarely the fingers have to meet the sides of the object, see
    :attr:`NarrowPlace.squareness`, each tried only where the one before leaves no
    grasp at any of :attr:`tilts`.
    """

    finger_force: float = 20.0
    """
    How hard each finger presses at most from now on, in newtons: enough for what lies
    on a counter, and little enough neither to sink into it nor to knock it away.
    """

    maximum_number_of_attempts: int = 8
    """
    How often the robot takes the object or sets it down before giving up.
    """

    time_per_action: timedelta = timedelta(seconds=20)
    """
    The simulated time every action may take from now on, little enough to give up early
    on a goal the arm only trembles in front of.
    """

    holding_reach: float = 0.01
    """
    How far from the tool frame a lifted object may be and still count as held, in
    metres.
    """

    withdrawal_height: float = 0.1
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

    _surfaces_before_taking: list[Body] = field(
        default_factory=list, init=False, repr=False
    )
    """
    The bodies the object may have lain on when it was last about to be taken.
    """

    def perform(self) -> None:
        """
        Move the object to its destination.

        :raises NoGraspFromStraightAbove: If the object fits between the fingers
            nowhere.
        :raises NotAtItsDestination: If it is not there after the last attempt.
        """
        self.episode.limit_finger_force(force=self.finger_force)
        self.episode.simulation_time_per_action = self.time_per_action
        for attempt in range(self.maximum_number_of_attempts):
            if not self.object_is_held:
                self.take_the_object(attempt=attempt)
            if self.object_is_held:
                self.set_the_object_down(attempt=attempt)
            else:
                logger.warning("%s is not held", self.graspable.root.name)
            if self.object_is_at_its_destination:
                return
            logger.warning(
                "%s is not at its destination after attempt %d",
                self.graspable.root.name,
                attempt + 1,
            )
        raise NotAtItsDestination(
            object_name=self.graspable.root.name.name,
            number_of_attempts=self.maximum_number_of_attempts,
        )

    @property
    def object_is_held(self) -> bool:
        """
        Whether the object hangs in the gripper, off what it lay on.
        """
        held = self.graspable.root
        if not self._surfaces_before_taking or not self.episode.holds(
            self.graspable, reach=self.holding_reach
        ):
            return False
        underside = self.episode.bounds.of_branch(held).lower[2]
        if underside > self._underside_before_taking + self.least_rise:
            return True
        return not BodyContacts(world=self.episode.world).touch(
            bodies=[held], others=self._surfaces_before_taking
        )

    @property
    def object_is_at_its_destination(self) -> bool:
        """
        Whether the object came to rest at its destination, the gripper off it.
        """
        self.episode.let_physics_run()
        moved = self.graspable.root
        destination = self.find_destination()
        contacts = BodyContacts(world=self.episode.world)
        return (
            not self.object_is_held
            and destination.lies_below(
                object_bounds=self.episode.bounds.of_branch(moved)
            )
            and contacts.touch(bodies=[moved], others=destination.bodies)
            and not (
                destination.avoided_bodies
                and contacts.touch(bodies=[moved], others=destination.avoided_bodies)
            )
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
        tilt, grasps = self.tilt_and_grasps(attempt=attempt)
        measured = grasps[attempt // len(self.tilts) % len(grasps)]
        self._underside_before_taking = episode.bounds.of_branch(held).lower[2]
        episode.get_clear()
        stands = episode.stands.stands_facing(episode.bounds.center_of(held))
        surfaces = episode.fixtures.bodies_near(
            episode.bounds.of_branch(held), margin=episode.handling_margin
        ) + episode.placement.objects_near(
            box=episode.bounds.of_branch(held),
            besides=held,
            margin=episode.handling_margin,
        )
        self._surfaces_before_taking = list(surfaces)
        surface_height = self._underside_before_taking
        if self.knob_height is not None:
            surfaces.append(held)
            surface_height = episode.bounds.of_branch(held).upper[2] - self.knob_height
        steps: list[Callable[[], StatechartNode]] = [
            lambda: TakeFromStraightAboveAction(
                arm=episode.arm,
                grasp=measured.grasp,
                object_width=measured.object_width,
                surfaces=surfaces,
                surface_height=float(surface_height),
                room_for_the_arm=self.room_for_the_arm(tilt=tilt),
            )
        ]
        if stands:
            stand = Pose2Dimensional.from_pose(pose=stands[attempt % len(stands)])
            steps.insert(0, lambda: StandAction(planar_goal_pose=stand))
        outcome = episode.run_steps_in_turn(steps)
        if outcome.succeeded:
            return
        logger.warning("Taking the object failed: %s", outcome.failure)
        self.withdraw()

    def tilt_and_grasps(self, *, attempt: int) -> tuple[float, list[MeasuredGrasp]]:
        """
        :param attempt: How often the object was tried before, which chooses the first
            of :attr:`tilts` to look for a grasp at.
        :return: How far the hand leans back, in radians, and the grasps leaning that
            far; the first lean at which the object fits between the fingers.
        :raises NoGraspFromStraightAbove: If the object fits between the fingers at none
            of :attr:`tilts`.
        """
        episode = self.episode
        first = attempt % len(self.tilts)
        finger_length = (
            self.finger_reach if self.knob_height is None else self.knob_height
        )
        for squareness, tilt in itertools.product(
            self.accepted_squareness, self.tilts[first:] + self.tilts[:first]
        ):
            grasps = episode.grasps.from_straight_above_where_narrow(
                graspable=self.graspable,
                opening=episode.arm.end_effector.separation_when_open,
                finger_length=finger_length,
                least_squareness=squareness,
                tilt=tilt,
            )
            if grasps:
                return tilt, grasps
        raise NoGraspFromStraightAbove(object_name=self.graspable.root.name.name)

    def set_the_object_down(self, *, attempt: int) -> None:
        """
        Carry the held object to its destination and let go of it.

        :param attempt: How often the object was tried before, which chooses the spot.
        :raises NoPlacementSpot: If the destination has no free spot.
        """
        episode = self.episode
        destination = self.find_destination()
        if not destination.spots:
            raise NoPlacementSpot(body=self.graspable.root)
        spot = destination.spots[attempt % len(destination.spots)]
        lean = max(self.tilt_of_the_hand, self.lean_when_setting_down)
        hand_direction = (
            math.sin(lean) * episode.stands.kitchen_direction
            - math.cos(lean) * np.array([0.0, 0.0, 1.0])
            if lean > self.tilt_of_the_hand
            else None
        )
        outcome = episode.run(
            [
                SetDownFromAboveAction(
                    arm=episode.arm,
                    held=self.graspable.root,
                    spot=Point3Dimensional(*spot, reference_frame=episode.world.root),
                    destination_bodies=destination.bodies
                    + episode.placement.objects_near(
                        box=destination.bounds, besides=self.graspable.root
                    ),
                    dropped_in=destination.dropped_in,
                    raised_first=destination.raised_first,
                    room_for_the_arm=self.room_for_the_arm(tilt=lean),
                    hand_direction=hand_direction,
                    entry=(
                        -self.distance_of_the_entry * episode.stands.kitchen_direction
                        if self.distance_of_the_entry > 0
                        else None
                    ),
                )
            ]
        )
        if not outcome.succeeded:
            logger.warning("Setting the object down failed: %s", outcome.failure)
            self.withdraw()

    def withdraw(self) -> None:
        """
        Open the gripper, raise the hand as far as it goes and back the base off.
        """
        episode = self.episode
        episode.run(
            [WithdrawFromAboveAction(arm=episode.arm, height=self.withdrawal_height)]
        )
        episode.run([BackOffAction(distance=self.back_off_distance)])

    @property
    def tilt_of_the_hand(self) -> float:
        """
        How far the hand leans from pointing straight down, in radians.
        """
        gripper = self.episode.arm.end_effector
        world_T_tool = gripper.tool_frame.global_pose.to_np()
        approach = world_T_tool[:3, :3] @ gripper.approach_axis.to_np()[:3]
        return float(math.acos(np.clip(-approach[2], -1.0, 1.0)))

    @staticmethod
    def room_for_the_arm(
        *, tilt: float, room_when_straight: float = 0.3, least_room: float = 0.1
    ) -> float:
        """
        :param tilt: How far the hand leans back, in radians.
        :param room_when_straight: The room the arm needs above a hand pointing straight
            down, in metres.
        :param least_room: The room it needs at least, in metres.
        :return: How far below every obstacle the tool frame is led, in metres.
        """
        return max(least_room, room_when_straight * math.cos(2 * tilt))
