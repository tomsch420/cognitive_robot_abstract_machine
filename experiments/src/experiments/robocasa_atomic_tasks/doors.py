"""
A PR2 performs RoboCasa's door tasks (``kitchen_doors.py``): it swings the doors of
cabinets, the microwave, the fridge, the oven, the dishwasher and the toaster oven open
or shut by their handles.
"""

from __future__ import annotations

from abc import ABC
from dataclasses import dataclass, replace

import numpy as np

from coraplex.plans.executors import PlanOutcome
from coraplex.robot_plans.actions.core.robot_body import SetGripperAction
from experiments.robocasa_atomic_tasks.door_handles import RoboCasaDoorHandleSplitter
from experiments.robocasa_atomic_tasks.episode import RoboCasaEpisode
from experiments.robocasa_atomic_tasks.let_down_doors import (
    CloseTheDoorByItsHandleAction,
    LetTheDoorDownByItsHandleAction,
)
from experiments.robocasa_atomic_tasks.robocasa_names import FixtureJointRole
from experiments.robocasa_atomic_tasks.sink_actions import BackOffAction
from experiments.robocasa_atomic_tasks.tasks import DoorShareTask, JointGoal
from semantic_digital_twin.adapters.robocasa_dataset.mujoco_compat import (
    robocasa_version_assertions_relaxed,
)
from semantic_digital_twin.datastructures.definitions import GripperState
from semantic_digital_twin.semantic_annotations.semantic_annotations import Door, Handle

with robocasa_version_assertions_relaxed():
    from robocasa.models.scenes.scene_registry import LayoutType

# %% the doors of the fixture a task refers to


@dataclass
class ManipulateFixtureDoors(DoorShareTask):
    """
    Swing every door of the fixture RoboCasa refers to as ``fxtr`` to a share of its
    travel.
    """

    share: float = 0.96
    """
    See :attr:`~experiments.robocasa_atomic_tasks.tasks.DoorShareTask.share`; RoboCasa
    takes a door for open from 0.9 on.
    """

    shortfall: float = 0.05
    """
    See :attr:`~experiments.robocasa_atomic_tasks.tasks.DoorShareTask.shortfall`.
    """

    opening_threshold_share: float = 0.05
    """
    See :attr:`~experiments.robocasa_atomic_tasks.tasks.DoorShareTask.opening_threshold_share`.
    """

    def joint_names(self, episode: RoboCasaEpisode) -> list[str]:
        return list(episode.environment.fxtr.door_joint_names)

    def doors(self, episode: RoboCasaEpisode) -> list[Door]:
        """
        :param episode: The episode the task is performed in.
        :return: The doors hanging from the joints of :meth:`joint_names`.
        """
        joint_names = self.joint_names(episode)
        return [
            door
            for door in episode.world.get_semantic_annotations_by_type(
                semantic_annotation_type=Door
            )
            if door.root.parent_connection.name.name in joint_names
        ]


@dataclass
class OpenCabinet(ManipulateFixtureDoors):
    """
    Swing the doors of the cabinet open.
    """


@dataclass
class CloseCabinet(ManipulateFixtureDoors):
    """
    Swing the open doors of the cabinet shut.
    """

    share: float = 0.0


@dataclass
class OpenMicrowave(ManipulateFixtureDoors):
    """
    Swing the microwave's door open.
    """


@dataclass
class CloseMicrowave(ManipulateFixtureDoors):
    """
    Swing the microwave's open door shut.
    """

    share: float = 0.0


@dataclass
class OpenFridge(ManipulateFixtureDoors):
    """
    Swing the doors of the fridge's cooling compartment open; RoboCasa leaves a freezer
    below it out of the task.
    """

    def joint_names(self, episode: RoboCasaEpisode) -> list[str]:
        return list(episode.environment.fxtr._fridge_door_joint_names)


@dataclass
class CloseFridge(OpenFridge):
    """
    Swing the open doors of the fridge's cooling compartment shut.
    """

    share: float = 0.0


# %% doors hinged at their bottom edge


@dataclass(kw_only=True)
class LetDownDoorTask(DoorShareTask, ABC):
    """
    A task about a door hinged at its bottom edge, which a physically simulated robot
    lets down by its handle from a stand to its left, and pushes shut from above.
    """

    downward_tilt: float = 0.6
    """
    See :attr:`~experiments.robocasa_atomic_tasks.tasks.DoorShareTask.downward_tilt`.
    """

    ajar_from_share: float = 0.25
    """
    The share of its travel from which on a door that did not open all the way is
    pressed down from above.
    """

    longest_push: float = 0.45
    """
    See :attr:`~experiments.robocasa_atomic_tasks.tasks.DoorShareTask.longest_push`.
    """

    def move_the_joint(self, episode: RoboCasaEpisode, *, goal: JointGoal) -> None:
        """
        Differs from :meth:`DoorShareTask.move_the_joint` in trying
        :class:`LetTheDoorDownByItsHandleAction` first to open the door in a physical
        simulation.
        """
        if not episode.physically_simulated or self.target_share(episode) == 0.0:
            super().move_the_joint(episode, goal=goal)
            return
        handle = episode.joints.part_moved_by(goal.joint_name)
        outcome = episode.run(
            [
                LetTheDoorDownByItsHandleAction.from_handle(
                    handle=handle, arm=episode.arm
                )
            ]
        )
        joint = episode.joints.connection(goal.joint_name)
        tolerance = self.shortfall * episode.joints.travel_of(joint)
        if outcome.succeeded and abs(joint.position - goal.world_position) <= tolerance:
            return
        self.let_go(episode, handle=handle)
        if joint.position > self.ajar_from_share * episode.joints.travel_of(joint):
            while joint.position < goal.world_position - tolerance:
                self.press_down(
                    episode,
                    goal=replace(
                        goal,
                        world_position=min(
                            goal.world_position, joint.position + self.longest_push
                        ),
                    ),
                ).raise_if_failed()
            return
        super().move_the_joint(episode, goal=goal)

    def let_go(self, episode: RoboCasaEpisode, *, handle: Handle) -> None:
        """
        Open the hand, back the base off and park the arms.

        :param episode: The episode the task is performed in.
        :param handle: The handle the hand may hold and brush on its way.
        """
        hand = episode.arm.end_effector
        with episode.allowances.gripper_may_touch(
            episode.arm, episode.fixtures.bodies_around(handle.root)
        ):
            for step in (
                SetGripperAction(
                    gripper_configuration=hand.default_configuration(
                        state_type=GripperState.OPEN
                    )
                ),
                BackOffAction(distance=self.back_off_distance),
                episode.create_parking_step(),
            ):
                episode.run([step])

    @staticmethod
    def press_down(episode: RoboCasaEpisode, *, goal: JointGoal) -> PlanOutcome:
        """
        Press the upper edge of a door standing ajar down with the fingertips.

        :param episode: The episode the task is performed in.
        :param goal: The joint the door hangs from and the position it is pressed to.
        :return: How the press ended.
        """
        handle = episode.joints.part_moved_by(goal.joint_name)
        joint = episode.joints.connection(goal.joint_name)
        plate = (
            joint.child.collision.bounding_box_collection_in_frame(
                reference_frame=joint.child
            )
            .bounding_box()
            .to_array_bounds()
        )
        world_T_plate = joint.child.global_pose.to_np()
        edge = (plate.lower + plate.upper) / 2
        edge[2] = plate.upper[2]
        point = world_T_plate[:3, :3] @ edge + world_T_plate[:3, 3]
        with episode.allowances.gripper_may_touch(
            episode.arm, episode.fixtures.bodies_around(handle.root)
        ):
            return episode.press_and_push(
                point, np.array([0.0, 0.0, -1.0]), joint, goal.world_position
            )


# %% the oven's door


@dataclass(kw_only=True)
class OvenDoorTask(ManipulateFixtureDoors):
    """
    Swing the oven's door to a share of its travel; in layout 2, since layout 1 has no
    oven.
    """

    layout: LayoutType = LayoutType.LAYOUT002

    def separate_handles(self, episode: RoboCasaEpisode) -> None:
        """
        Differs from :meth:`DoorShareTask.separate_handles` in cutting the handle out of
        the look of the door as well.
        """
        for door in self.doors(episode):
            RoboCasaDoorHandleSplitter().split_handle_off(door=door)


@dataclass(kw_only=True)
class OpenOven(OvenDoorTask):
    """
    Let the oven's door down.
    """

    def solve(self, episode: RoboCasaEpisode) -> None:
        """
        Differs from :meth:`DoorShareTask.solve` in letting the door down by
        :class:`LetTheDoorDownByItsHandleAction` when the episode is simulated
        physically.
        """
        if not episode.physically_simulated:
            super().solve(episode)
            return
        for door in self.doors(episode):
            episode.run(
                [
                    LetTheDoorDownByItsHandleAction.from_handle(
                        handle=door.handle, arm=episode.arm
                    )
                ]
            ).raise_if_failed()


@dataclass(kw_only=True)
class CloseOven(OvenDoorTask):
    """
    Swing the oven's let down door shut.
    """

    share: float = 0.0

    def solve(self, episode: RoboCasaEpisode) -> None:
        """
        Differs from :meth:`DoorShareTask.solve` in swinging the door shut by
        :class:`CloseTheDoorByItsHandleAction` when the episode is simulated physically.
        """
        if not episode.physically_simulated:
            super().solve(episode)
            return
        for door in self.doors(episode):
            episode.run(
                [
                    CloseTheDoorByItsHandleAction.from_handle(
                        handle=door.handle, arm=episode.arm
                    )
                ]
            ).raise_if_failed()


@dataclass
class OpenDishwasher(LetDownDoorTask, ManipulateFixtureDoors):
    """
    Let the dishwasher's door down.
    """


@dataclass
class CloseDishwasher(LetDownDoorTask, ManipulateFixtureDoors):
    """
    Swing the dishwasher's let down door shut.
    """

    share: float = 0.0


# %% the toaster oven's door


@dataclass
class OpenToasterOvenDoor(LetDownDoorTask):
    """
    Let the toaster oven's door down.
    """

    share: float = 0.96
    """
    See :attr:`~experiments.robocasa_atomic_tasks.tasks.DoorShareTask.share`; RoboCasa
    takes a door for open from 0.9 on.
    """

    shortfall: float = 0.05
    """
    See :attr:`~experiments.robocasa_atomic_tasks.tasks.DoorShareTask.shortfall`.
    """

    opening_threshold_share: float = 0.05
    """
    See :attr:`~experiments.robocasa_atomic_tasks.tasks.DoorShareTask.opening_threshold_share`.
    """

    def joint_names(self, episode: RoboCasaEpisode) -> list[str]:
        return [episode.environment.toaster_oven._joint_names[FixtureJointRole.DOOR]]


@dataclass
class CloseToasterOvenDoor(OpenToasterOvenDoor):
    """
    Swing the toaster oven's let down door shut.
    """

    share: float = 0.0
