"""
Pulling the oven's rack fully out with the PandaOmron in a physical simulation: the
gripper comes down onto the rack's front bar at a slant, grips it near the corner nearer
the robot, pulls, turns about the bar until it comes from straight above, pulls on, lets
the base pull the last bit, and lets go by opening the finger the bar does not lean on
and wiping the hand up and outwards off the bar, so that what it drags comes out too.

Each step is a plan of its own, planned from the world as the step before left it.
"""

from __future__ import annotations

from contextlib import AbstractContextManager
import logging
from dataclasses import dataclass, field

import numpy as np
from typing_extensions import Callable

from coraplex.plans.executors import PlanOutcome
from coraplex.plans.failures import MotionMadeNoProgress
from coraplex.robot_plans.actions.core.robot_body import (
    MoveFingersToWidthAction,
    SetGripperAction,
)
from cramph.composites import Parallel
from experiments.robocasa_atomic_tasks.episode import RoboCasaEpisode
from experiments.robocasa_atomic_tasks.geometry import ApproachFrame
from experiments.robocasa_atomic_tasks.skills import (
    MoveTheToolInAStraightLineAction,
    RaiseTheToolAction,
    ReachThroughFreeSpaceAction,
)
from giskardpy.motion_statechart.tasks.cartesian_tasks import HoldPose
from giskardpy.motion_statechart.tasks.joint_tasks import JointPositionList, JointState
from giskardpy.motion_statechart.weights import DefaultWeights
from krrood_spatial_math.spatial_types import HomogeneousTransformationMatrix, Pose
from semantic_digital_twin.collision_checking.collision_rules import (
    AllowCollisionBetweenGroups,
    AvoidCollisionBetweenGroups,
)
from semantic_digital_twin.datastructures.definitions import GripperState
from semantic_digital_twin.world_description.connections import ActiveConnection1DOF
from semantic_digital_twin.world_description.geometry import Box
from semantic_digital_twin.world_description.kinematic_chain import KinematicChain
from semantic_digital_twin.world_description.world_entity import Body

# %% pulling the rack out


@dataclass(kw_only=True)
class PullTheOvenRackOut:
    """
    Pulls the oven's rack fully out by its front bar and lets go of it.

    The defaults are those of the PandaOmron, standing where the episode composed it.
    """

    episode: RoboCasaEpisode
    """
    The episode the rack is pulled out in, simulated physically.
    """

    rack_joint: ActiveConnection1DOF
    """
    The joint the rack slides along; its position grows as the rack comes out.
    """

    door: Body
    """
    The oven's door, which the gripper may touch while it turns about the bar.
    """

    temperature_knob: Body
    """
    The oven's temperature knob, whose bodies the arm may brush while the gripper turns
    about the bar and pulls.
    """

    corner_inset: float = 0.03
    """
    How far in from the end of the front bar nearer the robot the gripper grips it, in
    metres.
    """

    torso_height: float = 0.02
    """
    The position the torso rises to before the gripper reaches for the bar, in metres.
    """

    reach_distance: float = 0.2
    """
    How far before the bar, along the slanted approach, the free space path leads the
    tool frame, in metres.
    """

    squeeze: float = 0.001
    """
    How far past the bar's height each finger is sent as it closes, in metres.
    """

    surroundings_buffer_zone_distance: float = 0.008
    """
    How close to everything else the robot may come throughout, in metres.
    """

    touch_tolerance: float = 0.004
    """
    How deep the robot may brush everything else before a motion counts as colliding, in
    metres.
    """

    first_tilt: float = np.radians(34)
    """
    How far below the horizontal the gripper comes onto the bar and pulls first, in
    radians.
    """

    first_pull: float = 0.064
    """
    How far the gripper pulls the bar at :attr:`first_tilt`, in metres: less than the
    palm comes before it reaches the door, which slopes up towards the robot.
    """

    second_tilt: float = np.radians(66.5)
    """
    How far below the horizontal the gripper turns about the bar before it pulls again,
    in radians, so that its palm clears the door.
    """

    second_pull: float = 0.071
    """
    How far the gripper pulls the bar at :attr:`second_tilt`, in metres.
    """

    third_pull: float = 0.015
    """
    How far the arm pulls the bar once the gripper comes from straight above, in metres,
    before the base pulls what is left.
    """

    final_overshoot: float = 0.01
    """
    How far past the rack's full travel the base pulls the bar in the end, in metres.
    """

    pulling_speed: float = 0.05
    """
    How fast the tool frame pulls the bar while the arm moves, in m/s.
    """

    base_pulling_speed: float = 0.03
    """
    How fast the tool frame pulls the bar while the base alone moves, in m/s.
    """

    wipe_out: float = 0.025
    """
    How far outwards the hand wipes off the bar once a finger opened, in metres.
    """

    wipe_up: float = 0.025
    """
    How far up the hand wipes off the bar once a finger opened, in metres.
    """

    wiping_speed: float = 0.02
    """
    How fast the hand wipes off the bar, in m/s.
    """

    lift_height: float = 0.1
    """
    How far the arm lifts the open hand off the bar before the robot backs away, in
    metres.
    """

    retreat_distance: float = 0.3
    """
    How far the robot backs away from the oven in the end, in metres.
    """

    fully_out_slack: float = 0.005
    """
    How short of its upper limit the rack may stop and still count as fully out, in
    metres.
    """

    pulls: int = 2
    """
    How often the robot at most takes hold of the bar and pulls, as long as the rack is
    not fully out.
    """

    failed_step: str | None = field(default=None, init=False)
    """
    The name of the step the last attempt failed in, if any.
    """

    def perform(self) -> None:
        """
        Pull the rack fully out and let go of it.

        :raises PlanFailure: Why a step failed.
        """
        self.attempt().raise_if_failed()

    def attempt(self) -> PlanOutcome:
        """
        Pull the rack fully out, taking hold of the bar again up to :attr:`pulls` times
        while it stops short, and let go of it, as far as the steps succeed.

        :return: How the last step run ended; the steps after a failed one are not run.
        """
        rack_T_grasp_point = self.rack_T_grasp_point()
        self.failed_step = None
        for _ in range(self.pulls):
            outcome = self.run_steps(
                steps=(
                    self.take_hold_of_the_bar,
                    self.pull_at_the_first_tilt,
                    self.pull_turning_about_the_bar,
                    self.pull_the_rest_with_the_base,
                ),
                rack_T_grasp_point=rack_T_grasp_point,
            )
            if not outcome.succeeded or self.travel_left() <= self.fully_out_slack:
                break
        if not outcome.succeeded:
            return outcome
        return self.run_steps(
            steps=(
                self.open_the_free_finger,
                self.wipe_off_the_bar,
                self.open_the_hand,
                self.lift_the_hand,
                self.back_away,
            ),
            rack_T_grasp_point=rack_T_grasp_point,
        )

    def run_steps(
        self,
        *,
        steps: tuple[Callable[..., PlanOutcome], ...],
        rack_T_grasp_point: np.ndarray,
    ) -> PlanOutcome:
        """
        Run the steps one after the other until one fails, naming it in
        :attr:`failed_step`.

        :param steps: Steps of this action, each taking where the gripper grips the bar.
        :param rack_T_grasp_point: Where the gripper grips the bar, in the rack's frame.
        :return: How the last step run ended.
        """
        for step in steps:
            outcome = step(rack_T_grasp_point=rack_T_grasp_point)
            logging.getLogger(__name__).info(
                "%s ended %s with the rack at %.4f",
                step.__name__,
                "succeeded" if outcome.succeeded else f"failed: {outcome.failure}",
                self.rack_joint.position,
            )
            if not outcome.succeeded:
                self.failed_step = step.__name__
                return outcome
        return outcome

    # %% the steps

    def take_hold_of_the_bar(self, *, rack_T_grasp_point: np.ndarray) -> PlanOutcome:
        """
        Open the gripper, move the torso to :attr:`torso_height`, reach through the free
        space to :attr:`reach_distance` before the grasp point, go straight onto it at
        :attr:`first_tilt` and close the fingers on the bar.

        :param rack_T_grasp_point: Where the gripper grips the bar, in the rack's frame.
        :return: How the last step run ended.
        """
        arm = self.episode.arm
        gripper = arm.end_effector
        grasp_point = self.world_point(rack_T_point=rack_T_grasp_point)
        above_the_bar = grasp_point - self.reach_distance * self.approach(
            tilt=self.first_tilt
        )
        with self.touching_allowed(gripper_may_touch=[self.rack]):
            return self.episode.run_steps_in_turn(
                [
                    lambda: SetGripperAction(
                        gripper_configuration=gripper.default_configuration(
                            GripperState.OPEN
                        )
                    ),
                    lambda: JointPositionList(
                        goal_state=JointState(
                            connections=[self.torso], target_values=[self.torso_height]
                        )
                    ),
                    lambda: ReachThroughFreeSpaceAction(
                        goal=self.tool_goal(
                            position=above_the_bar, tilt=self.first_tilt
                        ),
                        arm=arm,
                    ),
                    lambda: MoveTheToolInAStraightLineAction(
                        arm=arm,
                        target_pose=self.tool_goal(
                            position=grasp_point, tilt=self.first_tilt
                        ),
                        hold_base=False,
                    ),
                    lambda: MoveFingersToWidthAction(
                        two_finger_gripper=gripper,
                        width=self.front_bar().scale.z,
                        squeeze=self.squeeze,
                    ),
                ]
            )

    def pull_at_the_first_tilt(self, *, rack_T_grasp_point: np.ndarray) -> PlanOutcome:
        """
        Pull the bar by :attr:`first_pull` at :attr:`first_tilt`, as far as it goes.

        :param rack_T_grasp_point: Where the gripper grips the bar, in the rack's frame.
        :return: How the run ended, see :meth:`forgive_a_stall`.
        """
        with self.touching_allowed(gripper_may_touch=[self.rack]):
            return self.forgive_a_stall(
                outcome=self.episode.run(
                    [
                        self.pull(
                            rack_T_grasp_point=rack_T_grasp_point,
                            tilt=self.first_tilt,
                            distance=self.first_pull,
                        )
                    ]
                )
            )

    def pull_turning_about_the_bar(
        self, *, rack_T_grasp_point: np.ndarray
    ) -> PlanOutcome:
        """
        Turn the gripper about the bar to :attr:`second_tilt`, the gripper touching the
        door meanwhile, pull by :attr:`second_pull`, turn it until it comes from
        straight above and pull by :attr:`third_pull`, where that is not 0, each as far
        as it goes; the arm may brush the temperature knob throughout.

        :param rack_T_grasp_point: Where the gripper grips the bar, in the rack's frame.
        :return: How the last turn ended, or the first turn or pull that failed, see
            :meth:`forgive_a_stall`.
        """
        from_above = np.pi / 2
        colliding = set(self.episode.world.bodies_with_collision)
        brushed = tuple(
            entity
            for entity in self.episode.world.get_kinematic_structure_entities_of_branch(
                self.temperature_knob
            )
            if entity in colliding
        )
        for tilt, distance in (
            (self.second_tilt, self.second_pull),
            (from_above, self.third_pull),
        ):
            with self.touching_allowed(
                gripper_may_touch=[self.rack, self.door], arm_may_touch=brushed
            ):
                turned = self.forgive_a_stall(
                    outcome=self.episode.run(
                        [
                            self.pull(
                                rack_T_grasp_point=rack_T_grasp_point,
                                tilt=tilt,
                                distance=0.0,
                            )
                        ]
                    )
                )
            if not turned.succeeded:
                return turned
            if distance == 0.0:
                continue
            with self.touching_allowed(
                gripper_may_touch=[self.rack], arm_may_touch=brushed
            ):
                pulled = self.forgive_a_stall(
                    outcome=self.episode.run(
                        [
                            self.pull(
                                rack_T_grasp_point=rack_T_grasp_point,
                                tilt=tilt,
                                distance=distance,
                            )
                        ]
                    )
                )
            if not pulled.succeeded:
                return pulled
        return turned

    def pull_the_rest_with_the_base(
        self, *, rack_T_grasp_point: np.ndarray
    ) -> PlanOutcome:
        """
        Pull the bar straight out by the rest of the rack's travel and
        :attr:`final_overshoot`, the base driving back while the arm and the torso hold
        still, as far as it goes; a rack already fully out is left as it is.

        :param rack_T_grasp_point: Where the gripper grips the bar, in the rack's frame.
        :return: How the run ended, see :meth:`forgive_a_stall`.
        """
        travel_left = self.travel_left()
        if travel_left <= 0.0:
            return PlanOutcome()
        with self.touching_allowed(gripper_may_touch=[self.rack]):
            pulled = self.episode.run(
                [
                    Parallel(
                        nodes=[
                            self.hold(connections=[*self.arm_joints, self.torso]),
                            self.move_the_tool_by(
                                offset=(travel_left + self.final_overshoot)
                                * self.pull_direction(),
                                speed=self.base_pulling_speed,
                                hold_base=False,
                            ),
                        ]
                    )
                ]
            )
        return self.forgive_a_stall(outcome=pulled)

    def open_the_free_finger(self, *, rack_T_grasp_point: np.ndarray) -> PlanOutcome:
        """
        Open the finger the bar does not lean on, the arm, the torso and the base
        holding still.

        :param rack_T_grasp_point: Where the gripper gripped the bar, in the rack's
            frame.
        :return: How the run ended, see :meth:`forgive_a_stall`; the arm gives way as
            the bar lets go.
        """
        free_finger = self.free_finger()
        with self.touching_allowed(gripper_may_touch=[self.rack]):
            return self.forgive_a_stall(
                outcome=self.episode.run(
                    [
                        Parallel(
                            nodes=[
                                self.hold(connections=[*self.arm_joints, self.torso]),
                                self.base_hold(),
                                self.open_fingers(fingers=[free_finger]),
                            ]
                        )
                    ]
                )
            )

    def wipe_off_the_bar(self, *, rack_T_grasp_point: np.ndarray) -> PlanOutcome:
        """
        Wipe the hand up and outwards off the bar, so that what it drags comes out too,
        the fingers and the base holding still; a hand the bar stops short counts as
        wiped off as far as it goes.

        :param rack_T_grasp_point: Where the gripper gripped the bar, in the rack's
            frame.
        :return: How the run ended, see :meth:`forgive_a_stall`.
        """
        fingers = list(self.episode.arm.end_effector.finger_connections)
        with self.touching_allowed(gripper_may_touch=[self.rack]):
            wiped = self.episode.run(
                [
                    Parallel(
                        nodes=[
                            self.hold(connections=fingers),
                            self.move_the_tool_by(
                                offset=self.wipe_out * self.pull_direction()
                                + self.wipe_up * np.array([0.0, 0.0, 1.0]),
                                speed=self.wiping_speed,
                                hold_base=True,
                            ),
                        ]
                    )
                ]
            )
        return self.forgive_a_stall(outcome=wiped)

    def open_the_hand(self, *, rack_T_grasp_point: np.ndarray) -> PlanOutcome:
        """
        Open both fingers off the bar, the finger the bar leans on, the torso and the
        base holding still, so that the hand gives way outwards instead of that finger
        pushing the rack back in.

        :param rack_T_grasp_point: Where the gripper gripped the bar, in the rack's
            frame.
        :return: How the run ended, see :meth:`forgive_a_stall`.
        """
        free_finger = self.free_finger()
        leaned_on = next(
            finger
            for finger in self.episode.arm.end_effector.finger_connections
            if finger != free_finger
        )
        with self.touching_allowed(gripper_may_touch=[self.rack]):
            return self.forgive_a_stall(
                outcome=self.episode.run(
                    [
                        Parallel(
                            nodes=[
                                self.hold(connections=[self.torso]),
                                HoldPose(
                                    name="hold the finger the bar leans on",
                                    kinematic_chain=KinematicChain(
                                        root=self.episode.world.root,
                                        tip=leaned_on.child,
                                    ),
                                ),
                                self.base_hold(),
                                self.open_fingers(
                                    fingers=list(
                                        self.episode.arm.end_effector.finger_connections
                                    )
                                ),
                            ]
                        )
                    ]
                )
            )

    def lift_the_hand(self, *, rack_T_grasp_point: np.ndarray) -> PlanOutcome:
        """
        Lift the open hand off the bar by :attr:`lift_height` with the arm, which leaves
        the torso below the door, the base holding still.

        :param rack_T_grasp_point: Where the gripper gripped the bar, in the rack's
            frame.
        :return: How the run ended.
        """
        with self.touching_allowed(gripper_may_touch=[self.rack]):
            return self.episode.run(
                [
                    RaiseTheToolAction(
                        arm=self.episode.arm, height=self.lift_height, hold_base=True
                    )
                ]
            )

    def back_away(self, *, rack_T_grasp_point: np.ndarray) -> PlanOutcome:
        """
        Back the robot away from the oven by :attr:`retreat_distance`, the arm, the
        fingers and the torso holding still.

        :param rack_T_grasp_point: Where the gripper gripped the bar, in the rack's
            frame.
        :return: How the run ended.
        """
        fingers = list(self.episode.arm.end_effector.finger_connections)
        with self.touching_allowed(gripper_may_touch=[self.rack]):
            return self.episode.run(
                [
                    Parallel(
                        nodes=[
                            self.hold(
                                connections=[*self.arm_joints, *fingers, self.torso]
                            ),
                            self.move_the_tool_by(
                                offset=self.retreat_distance * self.pull_direction(),
                                speed=self.pulling_speed,
                                hold_base=False,
                            ),
                        ]
                    )
                ]
            )

    def forgive_a_stall(self, *, outcome: PlanOutcome) -> PlanOutcome:
        """
        :param outcome: How a run that moves the bar or the hand along it ended.
        :return: The outcome, but succeeded where the run only stopped approaching its
            goal, having moved the bar or the hand as far as they go.
        """
        if isinstance(outcome.failure, MotionMadeNoProgress):
            return PlanOutcome()
        return outcome

    # %% motions

    def pull(
        self, *, rack_T_grasp_point: np.ndarray, tilt: float, distance: float
    ) -> MoveTheToolInAStraightLineAction:
        """
        :param rack_T_grasp_point: Where the gripper grips the bar, in the rack's frame.
        :param tilt: How far below the horizontal the gripper comes onto the bar, in
            radians.
        :param distance: How far the bar is pulled out, in metres, at most the rack's
            :meth:`travel_left`; 0 turns the gripper about the bar where it is, the
            base holding still.
        :return: A new action moving the gripper straight to the grasp point as the bar
            stands, moved out by the distance, at the tilt.
        """
        target = (
            self.world_point(rack_T_point=rack_T_grasp_point)
            + min(distance, self.travel_left()) * self.pull_direction()
        )
        return MoveTheToolInAStraightLineAction(
            arm=self.episode.arm,
            target_pose=self.tool_goal(position=target, tilt=tilt),
            cruise_linear_velocity=self.pulling_speed,
            hold_base=distance == 0.0,
        )

    def move_the_tool_by(
        self, *, offset: np.ndarray, speed: float, hold_base: bool
    ) -> MoveTheToolInAStraightLineAction:
        """
        :param offset: How far the tool frame moves, in the world's root frame, in
            metres.
        :param speed: How fast it moves, in m/s.
        :param hold_base: Whether the base stands still meanwhile.
        :return: A new action moving the tool frame in a straight line by the offset,
            turned as it is.
        """
        world_T_tool = (
            self.episode.arm.end_effector.tool_frame.global_pose.to_np().copy()
        )
        world_T_tool[:3, 3] += offset
        return MoveTheToolInAStraightLineAction(
            arm=self.episode.arm,
            target_pose=HomogeneousTransformationMatrix(
                world_T_tool, reference_frame=self.episode.world.root
            ).pose,
            cruise_linear_velocity=speed,
            hold_base=hold_base,
        )

    def hold(self, *, connections: list[ActiveConnection1DOF]) -> JointPositionList:
        """
        :param connections: The joints held.
        :return: A new task keeping the joints where they stand, weighted above
            collision avoidance.
        """
        return JointPositionList(
            goal_state=JointState(
                connections=connections,
                target_values=[connection.position for connection in connections],
            ),
            weight=DefaultWeights.WEIGHT_ABOVE_COLLISION_AVOIDANCE,
        )

    def open_fingers(self, *, fingers: list[ActiveConnection1DOF]) -> JointPositionList:
        """
        :param fingers: Finger joints of the gripper.
        :return: A new goal moving the fingers to where they stand in the open gripper.
        """
        return JointPositionList(
            goal_state=JointState(
                connections=fingers,
                target_values=[self.open_position(finger=finger) for finger in fingers],
            )
        )

    def base_hold(self) -> HoldPose:
        """
        :return: A new task keeping the robot's base at the pose it has when the task
            starts.
        """
        return HoldPose(
            name="hold base",
            kinematic_chain=KinematicChain(
                root=self.episode.world.root, tip=self.episode.robot.root
            ),
        )

    def touching_allowed(
        self, *, gripper_may_touch: list[Body], arm_may_touch: tuple[Body, ...] = ()
    ) -> AbstractContextManager[None]:
        """
        :param gripper_may_touch: The bodies the gripper may touch.
        :param arm_may_touch: The bodies the rest of the arm may touch.
        :return: A context in which the robot keeps
            :attr:`surroundings_buffer_zone_distance` from everything else but these,
            brushing it by at most :attr:`touch_tolerance`.
        """
        robot = set(self.episode.robot.bodies)
        return self.episode.allowances.rules_applied(
            ignore_rules=[
                AllowCollisionBetweenGroups(
                    body_group_a=list(
                        self.episode.arm.end_effector.bodies_with_collision
                    ),
                    body_group_b=gripper_may_touch,
                ),
                *(
                    [
                        AllowCollisionBetweenGroups(
                            body_group_a=list(self.episode.arm.bodies_with_collision),
                            body_group_b=list(arm_may_touch),
                        )
                    ]
                    if arm_may_touch
                    else []
                ),
            ],
            default_rules=[
                AvoidCollisionBetweenGroups(
                    body_group_a=list(self.episode.robot.bodies_with_collision),
                    body_group_b=[
                        body
                        for body in self.episode.world.bodies_with_collision
                        if body not in robot
                    ],
                    buffer_zone_distance=self.surroundings_buffer_zone_distance,
                    violated_distance=-self.touch_tolerance,
                )
            ],
        )

    # %% geometry

    @property
    def rack(self) -> Body:
        """
        The rack's body.
        """
        return self.rack_joint.child

    @property
    def torso(self) -> ActiveConnection1DOF:
        """
        The joint lifting the robot's torso.
        """
        (torso,) = self.episode.robot.mobile_base.torso.active_connections
        return torso

    @property
    def arm_joints(self) -> list[ActiveConnection1DOF]:
        """
        The joints of the arm, without the fingers' and the torso's.
        """
        fingers = set(self.episode.arm.end_effector.finger_connections)
        return [
            connection
            for connection in self.episode.arm.active_connections
            if isinstance(connection, ActiveConnection1DOF)
            and connection not in fingers
            and connection != self.torso
        ]

    def pull_direction(self) -> np.ndarray:
        """
        :return: The horizontal unit vector the rack comes out along.
        """
        parent = self.rack_joint.parent.global_pose.to_np()[:3, :3]
        direction = parent @ self.rack_joint.screw_axis.unit_direction.to_np()[:3]
        direction[2] = 0.0
        return direction / np.linalg.norm(direction)

    def travel_left(self) -> float:
        """
        :return: How far the rack has yet to slide out until it is fully out, in metres.
        """
        return self.rack_joint.dof.limits.upper.position - self.rack_joint.position

    def approach(self, *, tilt: float) -> np.ndarray:
        """
        :param tilt: How far below the horizontal the gripper comes onto the bar, in
            radians.
        :return: The unit vector the gripper comes onto the bar along: into the oven and
            down.
        """
        return -np.cos(tilt) * self.pull_direction() - np.sin(tilt) * np.array(
            [0.0, 0.0, 1.0]
        )

    def tool_goal(self, *, position: np.ndarray, tilt: float) -> Pose:
        """
        :param position: Where the grasp lies, in the world's root frame.
        :param tilt: How far below the horizontal the gripper comes onto the bar, in
            radians.
        :return: The tool frame goal gripping the bar at the position, the fingers
            closing across it in the plane of the approach.
        """
        closing = -np.sin(tilt) * self.pull_direction() + np.cos(tilt) * np.array(
            [0.0, 0.0, 1.0]
        )
        world_T_grasp = ApproachFrame(
            position=position, approach=self.approach(tilt=tilt), closing=closing
        ).in_reference_frame(self.episode.world.root)
        return self.episode.arm.end_effector.tool_frame_goal_for_grasp(
            world_T_grasp.pose
        )

    def front_bar(self) -> Box:
        """
        :return: The box of the rack's collision that reaches furthest out of the oven.
        """
        world_T_rack = self.rack.global_pose.to_np()
        return max(
            (shape for shape in self.rack.collision.shapes if isinstance(shape, Box)),
            key=lambda box: (
                (world_T_rack @ box.origin.to_np())[:3, 3] @ self.pull_direction()
            ),
        )

    def rack_T_grasp_point(self) -> np.ndarray:
        """
        :return: The point on the middle line of :meth:`front_bar`
            :attr:`corner_inset` in from its end nearer the robot's base, in the rack's
            frame.
        """
        bar = self.front_bar()
        rack_T_bar = bar.origin.to_np()
        half_lengths = np.array([bar.scale.x, bar.scale.y, bar.scale.z]) / 2
        long_axis = int(np.argmax(half_lengths))
        along = rack_T_bar[:3, long_axis]
        ends = [
            rack_T_bar[:3, 3]
            + sign * (half_lengths[long_axis] - self.corner_inset) * along
            for sign in (-1.0, 1.0)
        ]
        world_T_rack = self.rack.global_pose.to_np()
        base = self.episode.robot.root.global_pose.to_np()[:3, 3]
        return min(
            ends,
            key=lambda end: np.linalg.norm(
                (world_T_rack[:3, :3] @ end + world_T_rack[:3, 3] - base)[:2]
            ),
        )

    def world_point(self, *, rack_T_point: np.ndarray) -> np.ndarray:
        """
        :param rack_T_point: A point in the rack's frame.
        :return: The point in the world's root frame, as the rack stands now.
        """
        world_T_rack = self.rack.global_pose.to_np()
        return world_T_rack[:3, :3] @ rack_T_point + world_T_rack[:3, 3]

    def free_finger(self) -> ActiveConnection1DOF:
        """
        :return: The finger joint whose finger lies furthest out of the oven: pulling
            drags the bar with the other finger, so the bar does not lean on this one.
        """
        return max(
            self.episode.arm.end_effector.finger_connections,
            key=lambda finger: (
                finger.child.global_pose.to_np()[:3, 3] @ self.pull_direction()
            ),
        )

    def open_position(self, *, finger: ActiveConnection1DOF) -> float:
        """
        :param finger: One of the gripper's finger joints.
        :return: The position the finger stands at in the open gripper.
        """
        state = self.episode.arm.end_effector.default_configuration(
            GripperState.OPEN
        ).joint_state
        return next(
            target
            for connection, target in zip(state.connections, state.target_values)
            if connection == finger
        )
