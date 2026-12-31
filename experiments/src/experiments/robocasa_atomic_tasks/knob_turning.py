"""
Turning the knob of a stove with the PandaOmron: the steps it takes, how it stands and
takes the knob, and taking the knob again where the hand slips off it.
"""

from __future__ import annotations

import dataclasses
import math
from abc import ABC, abstractmethod
from dataclasses import dataclass

from coraplex.robot_plans.actions.core.pick_up import GraspingAction
from coraplex.robot_plans.actions.core.robot_body import (
    MoveManipulatorAction,
    SetGripperAction,
)
from coraplex.robot_plans.mixins import HasGraspApproach
from cramph.node import StatechartNode
from experiments.robocasa_atomic_tasks.episode import RoboCasaEpisode
from experiments.robocasa_atomic_tasks.exceptions import (
    KnobNotTurned,
    NoClearStandAtTheKnob,
)
from experiments.robocasa_atomic_tasks.sink_actions import BackOffAction
from experiments.robocasa_atomic_tasks.skills import DriveJoint, StandAction
from experiments.robocasa_atomic_tasks.stands import StandCandidates
from experiments.robocasa_atomic_tasks.tasks import JointGoal
from krrood.parametrization.trials.records import TrialParameters
from krrood.parametrization.trials.steps import TrialStep
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix3Dimensional,
    Pose3Dimensional,
)
from krrood_spatial_math.spatial_types_2_dimensional import Pose2Dimensional
from semantic_digital_twin.datastructures.definitions import GripperState
from semantic_digital_twin.grasping.grasp_candidates import GraspCandidate
from semantic_digital_twin.world_description.connections import ActiveConnection1DOF

# %% what the steps act on


@dataclass(kw_only=True)
class GraspedKnob:
    """
    The knob of an episode, how the hand takes it and where it is turned to.
    """

    episode: RoboCasaEpisode
    """
    The episode, physically simulated.
    """

    joint: ActiveConnection1DOF
    """
    The joint the knob turns about.
    """

    goal_position: float
    """
    The position the joint is to be turned to.
    """

    grasp: GraspCandidate
    """
    The grasp the hand takes the knob's bar by.
    """

    @property
    def distance_left_to_turn(self) -> float:
        """
        How far the knob is from where it is to be turned to, in radians.
        """
        return float(abs(self.joint.position - self.goal_position))

    @property
    def share_closing_towards_the_kitchen(self) -> float:
        """
        How much the fingers close along the way from the robot into the kitchen: 1
        where they do so straight, 0 where they close sideways.
        """
        episode = self.episode
        root_T_grasp = episode.world.transform(
            spatial_object=self.grasp.grasp_pose, target_frame=episode.world.root
        ).to_np()
        return float(abs(root_T_grasp[:3, 1] @ episode.stands.kitchen_direction))

    def tool_goal(self, *, distance: float) -> Pose3Dimensional:
        """
        :param distance: How far back from the grasp along its approach, in metres.
        :return: Where the tool frame then is, moving with the knob.
        """
        return HasGraspApproach.pre_grasp_pose(
            reference_T_grasp=self.grasp.grasp_pose,
            end_effector=self.episode.arm.end_effector,
            distance=distance,
        )

    def hand_motion(self, *, distance: float) -> MoveManipulatorAction:
        """
        :param distance: How far back from the grasp along its approach, in metres.
        :return: A new action moving the hand there.
        """
        return MoveManipulatorAction(
            arm=self.episode.arm,
            goal_pose=self.tool_goal(distance=distance),
            allow_gripper_collision=True,
        )

    def hand_opening(self) -> SetGripperAction:
        """
        :return: A new action opening the hand.
        """
        return SetGripperAction(
            gripper_configuration=self.episode.arm.end_effector.default_configuration(
                state_type=GripperState.OPEN
            )
        )


# %% the kinds of step


@dataclass(kw_only=True)
class KnobStep(TrialStep, ABC):
    """
    One step of turning a knob.
    """

    @abstractmethod
    def actions(self, *, knob: GraspedKnob) -> list[StatechartNode]:
        """
        :param knob: The knob, as the step before left it.
        :return: What the robot does in this step, one after another.
        """


@dataclass(kw_only=True)
class ReachTheKnob(KnobStep):
    """
    Opening the hand and leading it to in front of the knob.
    """

    clearance: float
    """
    How far back from the grasp the hand stops, in metres.
    """

    def actions(self, *, knob: GraspedKnob) -> list[StatechartNode]:
        return [knob.hand_opening(), knob.hand_motion(distance=self.clearance)]


@dataclass(kw_only=True)
class TakeHoldOfTheKnob(KnobStep):
    """
    Moving the hand onto the knob's bar and closing it.
    """

    approach_clearance: float
    """
    How far back from the bar the last straight approach begins, in metres.
    """

    def actions(self, *, knob: GraspedKnob) -> list[StatechartNode]:
        return [
            GraspingAction(
                grasp_candidate=knob.grasp,
                arm=knob.episode.arm,
                approach_clearance=self.approach_clearance,
            )
        ]


@dataclass(kw_only=True)
class TurnTheKnob(KnobStep):
    """
    Turning the knob with the hand that holds it.
    """

    share_of_the_way: float
    """
    How much of the way still left to its goal the knob is turned.
    """

    def actions(self, *, knob: GraspedKnob) -> list[StatechartNode]:
        start = knob.joint.position
        return [
            DriveJoint(
                tip_link=knob.episode.arm.end_effector.tool_frame,
                environment_link=knob.grasp.graspable.root,
                joint=knob.joint,
                goal_position=start
                + self.share_of_the_way * (knob.goal_position - start),
            )
        ]


@dataclass(kw_only=True)
class LetGoOfTheKnob(KnobStep):
    """
    Opening the hand where it is.
    """

    def actions(self, *, knob: GraspedKnob) -> list[StatechartNode]:
        return [knob.hand_opening()]


@dataclass(kw_only=True)
class WithdrawTheHand(KnobStep):
    """
    Moving the hand back off the knob along the way it came in.
    """

    distance: float
    """
    How far back from the grasp the hand moves, in metres.
    """

    def actions(self, *, knob: GraspedKnob) -> list[StatechartNode]:
        return [knob.hand_motion(distance=self.distance)]


@dataclass(kw_only=True)
class BackTheBaseOff(KnobStep):
    """
    Driving the base straight back.
    """

    distance: float
    """
    How far the base drives, in metres.
    """

    def actions(self, *, knob: GraspedKnob) -> list[StatechartNode]:
        return [BackOffAction(distance=self.distance)]


@dataclass(kw_only=True)
class ParkTheArms(KnobStep):
    """
    Parking the arms.
    """

    def actions(self, *, knob: GraspedKnob) -> list[StatechartNode]:
        return [knob.episode.create_parking_step()]


# %% how the knob is taken


@dataclass(kw_only=True)
class KnobParameters(TrialParameters):
    """
    How the robot stands and takes the knob, whatever steps it goes through.
    """

    stand_distance: float
    """
    How far in front of the knob the base stands, in metres.
    """

    stand_offset_to_the_left: float
    """
    How far to the robot's left of the knob the base stands, in metres.
    """

    approach_tilt: float
    """
    How far the hand's approach is tilted from the knob's axis towards the robot, in
    radians.
    """

    hand_turned_around: bool
    """
    Whether the hand is turned by half a turn about its approach, which leaves the
    fingers on the same sides of the bar but the wrist elsewhere in its range.
    """

    grasp_height: float
    """
    How much further out than the deepest grasp the hand takes the bar, in metres, which
    keeps the hand off the counter and the stove around the knob.
    """


# %% turning the knob


@dataclass(kw_only=True)
class KnobTurner:
    """
    Turns one knob of a physically simulated episode to a position.
    """

    episode: RoboCasaEpisode
    """
    The episode, physically simulated.
    """

    goal: JointGoal
    """
    The joint the knob turns about and the position asked for.
    """

    parameters: KnobParameters
    """
    How the robot stands and takes the knob.
    """

    maximum_number_of_holds: int = 5
    """
    How often the knob is taken before giving up.
    """

    tolerance: float = 0.25
    """
    How far from its goal the knob may stay, in radians.
    """

    def stand(self) -> list[StandAction]:
        """
        :return: The step driving the base to the knob; empty where the robot does not
            keep clear of the kitchen there.
        """
        finder = dataclasses.replace(
            self.episode.stands,
            candidates=StandCandidates(
                distances=(self.parameters.stand_distance,),
                offsets_to_the_left=(self.parameters.stand_offset_to_the_left,),
                turns=(0.0,),
                number=1,
            ),
        )
        knob = self.episode.joints.part_moved_by(self.goal.joint_name)
        return [
            StandAction(planar_goal_pose=Pose2Dimensional.from_pose(pose=pose))
            for pose in finder.stands_facing(self.episode.bounds.center_of(knob.root))
        ]

    def grasped_knob(self) -> GraspedKnob:
        """
        :return: The knob as it stands now, and how the hand takes it there.
        """
        episode = self.episode
        joint = episode.joints.connection(self.goal.joint_name)
        gripper = episode.arm.end_effector
        grasp = episode.joints.knob_turned_by(joint).turning_grasp_candidates(
            direction=episode.stands.kitchen_direction,
            tilts=(self.parameters.approach_tilt,),
            fingers_reach=gripper.finger_links_reach_beyond_the_grasp,
        )[0]
        grasp_T_hand = HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
            x=-self.parameters.grasp_height,
            roll=math.pi if self.parameters.hand_turned_around else 0.0,
        )
        return GraspedKnob(
            episode=episode,
            joint=joint,
            goal_position=episode.joints.within_limits(joint, self.goal.world_position),
            grasp=GraspCandidate(
                graspable=grasp.graspable,
                grasp_pose=(
                    grasp.grasp_pose.to_coordinate_change() @ grasp_T_hand
                ).pose,
            ),
        )

    def turn(self) -> None:
        """
        Turn the knob, taking it again from where it stands as long as it is not at its
        goal, also after a step that failed.

        :raises NoClearStandAtTheKnob: If the robot has no clear place to stand.
        :raises KnobNotTurned: If the knob is not at its goal after the last hold.
        """
        episode = self.episode
        stand = self.stand()
        if not stand:
            raise NoClearStandAtTheKnob(joint_name=self.goal.joint_name)
        episode.run([episode.create_parking_step(), *stand]).raise_if_failed()
        knob = self.grasped_knob()
        for _ in range(self.maximum_number_of_holds):
            for step in (
                ReachTheKnob(clearance=0.12),
                TakeHoldOfTheKnob(approach_clearance=0.06),
                TurnTheKnob(share_of_the_way=1.0),
                LetGoOfTheKnob(),
                WithdrawTheHand(distance=0.15),
            ):
                episode.run(step.actions(knob=knob))
            if knob.distance_left_to_turn <= self.tolerance:
                return
            knob = self.grasped_knob()
        raise KnobNotTurned(
            joint_name=self.goal.joint_name,
            distance_left=knob.distance_left_to_turn,
            number_of_holds=self.maximum_number_of_holds,
        )
