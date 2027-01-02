"""
RoboCasa's atomic tasks as the robot performs them, and the kinds of tasks they share
their solutions by.

Every task is a subclass of :class:`RoboCasaAtomicTask` named after the RoboCasa task it
performs, in the module named after the RoboCasa file that defines that task.
"""

from __future__ import annotations

import logging
import math
from abc import ABC, abstractmethod
from contextlib import AbstractContextManager, nullcontext
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
from typing_extensions import Any

from coraplex.robot_plans.actions.core.robot_body import SetGripperAction
from experiments.robocasa_atomic_tasks.button_pressing import (
    ButtonPresser,
    LearnedPresses,
)
from experiments.robocasa_atomic_tasks.door_handles import ProtrudingHandleDetacher
from experiments.robocasa_atomic_tasks.episode import RoboCasaEpisode, ShuttingPush
from experiments.robocasa_atomic_tasks.exceptions import ButtonNotPressed
from experiments.robocasa_atomic_tasks.push_down import PushDown
from experiments.robocasa_atomic_tasks.recording import RobotViewVideo
from experiments.robocasa_atomic_tasks.robots import RobotModel
from experiments.robocasa_atomic_tasks.robocasa_names import RoboCasaObjectName
from experiments.robocasa_atomic_tasks.sink_actions import BackOffAction
from experiments.robocasa_atomic_tasks.stored_runs import (
    PlanRecorder,
    SimulatedMomentRecorder,
    StoredTaskRun,
)
from krrood.patterns.classproperty import classproperty
from semantic_digital_twin.adapters.robocasa_dataset.mujoco_compat import (
    robocasa_version_assertions_relaxed,
)

from semantic_digital_twin.datastructures.definitions import GripperState
from semantic_digital_twin.world_description.world_entity import Body

with robocasa_version_assertions_relaxed():
    from robocasa.models.scenes.scene_registry import LayoutType, StyleType

logger = logging.getLogger(__name__)


# %% one of RoboCasa's tasks, performed by the robot


@dataclass
class RoboCasaAtomicTask(ABC):
    """
    One of RoboCasa's atomic tasks, performed by a robot.

    A subclass is named after the RoboCasa task it performs and says, in :meth:`solve`,
    what the robot does.
    """

    layout: LayoutType = LayoutType.LAYOUT001
    """
    The kitchen layout.
    """

    style: StyleType = StyleType.STYLE001
    """
    The visual style of the kitchen.
    """

    seed: int | None = 0
    """
    The seed RoboCasa samples the objects and their placements with.
    """

    robot: RobotModel = RobotModel.PR2
    """
    The robot that performs the task.
    """

    touch_tolerance: float = 0.0
    """
    How deep a physically simulated robot may press into what it brushes before a
    motion is given up, in metres; see
    :meth:`~experiments.robocasa_atomic_tasks.fixtures.CollisionAllowances.
    brushing_tolerated`.
    """

    collision_avoidance: bool = True
    """
    Whether the robot avoids colliding with the kitchen and with itself while moving.
    """

    physics: bool = False
    """
    Whether the robot acts in a physical simulation of the kitchen in MuJoCo rather than
    a kinematic one.
    """

    video: Path | None = None
    """
    Where a video of the episode seen from the robot is written, if anywhere.
    """

    task_parameters: dict[str, Any] = field(default_factory=dict)
    """
    Arguments of the RoboCasa task itself, by name.
    """

    records_the_run: bool = False
    """
    Whether the world's state and the plans the robot performs are recorded as the
    physical simulation moves them, into :attr:`recorded_run`.
    """

    recorded_run: StoredTaskRun | None = field(default=None, init=False, repr=False)
    """
    The run as the world's state moved through it, once it is recorded.
    """

    episode: RoboCasaEpisode | None = field(default=None, init=False, repr=False)
    """
    The episode composed for the task, once it is.
    """

    @classproperty
    def robocasa_task_name(cls) -> str:
        """
        The name of the RoboCasa task environment performed, the name of the class.
        """
        return cls.__name__

    def compose(self) -> RoboCasaEpisode:
        """
        :return: A new episode of the task.
        """
        self.episode = RoboCasaEpisode.compose(
            self.robocasa_task_name,
            self.layout,
            self.style,
            self.robot.task_robot(),
            seed=self.seed,
            task_parameters=self.task_parameters or None,
        )
        return self.episode

    @abstractmethod
    def solve(self, episode: RoboCasaEpisode) -> None:
        """
        Have the robot perform the task.

        :param episode: The episode the task is performed in.
        """

    def run(self) -> bool:
        """
        Compose an episode, have the robot perform the task and judge it, also when
        performing it raises; a video, if asked for, shows the episode as far as it got,
        and so does :attr:`recorded_run`, with RoboCasa's judgement, if
        :attr:`records_the_run` and the episode is simulated physically.

        :return: Whether RoboCasa's own check finds the task accomplished.
        """
        episode = self.compose()
        logger.info("%s: %s", self.robocasa_task_name, episode.task.instruction)
        video = None
        if self.video is not None:
            video = RobotViewVideo(
                world=episode.world,
                robot=episode.robot,
                eye=episode.task_robot.video_eye(episode.robot),
                hidden_bodies=episode.task_robot.bodies_hidden_from_the_video(
                    episode.robot
                ),
                tool_frame=episode.arm.end_effector.tool_frame,
            )
        recorder = None
        try:
            with episode.executed(self.collision_avoidance, self.physics):
                if self.records_the_run and self.physics:
                    recorder = SimulatedMomentRecorder(
                        _world=episode.world, simulation=episode.simulation
                    )
                    plan_recorder = PlanRecorder(simulation=episode.simulation)
                    episode.executor_extensions.append(plan_recorder)
                with (
                    episode.allowances.brushing_tolerated(
                        robot=episode.robot, tolerance=self.touch_tolerance
                    )
                    if self.physics and self.touch_tolerance > 0.0
                    else nullcontext()
                ):
                    self.solve(episode)
                episode.let_physics_run()
            if video is not None:
                video.stop()
        finally:
            judgement = episode.judge.pass_judgement()
            if not judgement.accomplished:
                logger.info("RoboCasa judged the objects %s", judgement.judged_objects)
            if recorder is not None:
                self.recorded_run = StoredTaskRun(
                    task=self.robocasa_task_name,
                    layout=self.layout,
                    style=self.style,
                    seed=self.seed,
                    robot=self.robot,
                    degree_of_freedom_names=recorder.degree_of_freedom_names,
                    moments=recorder.finish(),
                    judgement=judgement,
                    plans=plan_recorder.plans,
                )
            if video is not None:
                video.render(self.video)
        return judgement.accomplished


# %% kinds of tasks


@dataclass
class JointGoalTask(RoboCasaAtomicTask, ABC):
    """
    A task accomplished by moving joints of the kitchen's fixtures to positions by the
    parts hanging from them, such as opening a door by its handle or turning a knob.
    """

    @abstractmethod
    def joint_goals(self, episode: RoboCasaEpisode) -> list[JointGoal]:
        """
        :param episode: The episode the task is performed in.
        :return: The joints to move, in the order they are moved.
        """

    full_scale_goal_distance: float | None = None
    """
    The distance to the part a joint moves from which on the robot keeps the configured
    buffer zones from the kitchen while moving that joint, in metres, see
    :meth:`RoboCasaEpisode.buffer_zones_scaled_towards`; ``None`` keeps them in full.
    """

    def solve(self, episode: RoboCasaEpisode) -> None:
        for goal in self.joint_goals(episode):
            with self.buffer_zones_scaled_towards_the_part_moved(
                episode=episode, goal=goal
            ):
                episode.operate(
                    joint_name=goal.joint_name, world_position=goal.world_position
                )

    def buffer_zones_scaled_towards_the_part_moved(
        self, *, episode: RoboCasaEpisode, goal: JointGoal
    ) -> AbstractContextManager[None]:
        """
        :param episode: The episode the task is performed in.
        :param goal: The joint moved within the context.
        :return: A context scaling the buffer zones towards the part `goal`'s joint
            moves by :attr:`full_scale_goal_distance`, or leaving them as they are.
        """
        if self.full_scale_goal_distance is None:
            return nullcontext()
        return episode.buffer_zones_scaled_towards(
            goal=episode.joints.part_moved_by(goal.joint_name).root,
            full_scale_goal_distance=self.full_scale_goal_distance,
        )


@dataclass
class JointGoal:
    """
    A joint of the kitchen and the position it is to be moved to.
    """

    joint_name: str
    """
    The name RoboCasa gives the joint.
    """

    world_position: float
    """
    The position, as the world states it.
    """


@dataclass
class DoorShareTask(JointGoalTask, ABC):
    """
    A task accomplished by moving the doors, drawers or racks of a fixture to a share of
    their travel; in a physical simulation, what is to be shut is pushed shut, see
    :meth:`RoboCasaEpisode.push_shut`.
    """

    touch_tolerance: float = 0.01
    """
    See :attr:`RoboCasaAtomicTask.touch_tolerance`.
    """

    share: float = 1.0
    """
    The share of their travel the joints are moved to: 0 closed, 1 fully open.
    """

    shortfall: float = 0.05
    """
    How far short of :attr:`share` the joints may stop in a physical simulation, as a
    share of their travel.
    """

    threshold: float = 0.01
    """
    How close to their positions the joints have to come for a hold of their part to be
    kept, as the world states them.
    """

    back_off_distance: float = 0.3
    """
    See :meth:`RoboCasaEpisode.operate`.
    """

    share_left_to_push: float = 0.3
    """
    See :meth:`RoboCasaEpisode.push_shut`.
    """

    downward_tilt: float = 0.0
    """
    See :attr:`ShuttingPush.downward_tilt`.
    """

    longest_push: float = math.inf
    """
    See :attr:`ShuttingPush.longest_push`.
    """

    opening_threshold_share: float = 0.0
    """
    How close at least that is for joints that are opened, as a share of their travel.
    """

    def compose(self) -> RoboCasaEpisode:
        """
        Differs from :meth:`RoboCasaAtomicTask.compose` in giving the parts to move
        handles of their own when the episode is simulated physically.
        """
        episode = super().compose()
        if self.physics:
            self.separate_handles(episode)
        return episode

    def separate_handles(self, episode: RoboCasaEpisode) -> None:
        """
        Give each part to move that is too wide for the gripper, as it is modelled in
        one piece with its handle, a handle of its own.

        :param episode: The episode the task is performed in, before its simulation.
        """
        opening = episode.arm.end_effector.separation_when_open
        for name in self.joint_names(episode):
            handle = episode.joints.part_moved_by(name)
            detached = ProtrudingHandleDetacher(widest=opening).detach_handle(
                part=handle.root
            )
            if detached is None:
                continue
            with episode.world.modify_world():
                episode.world.remove_semantic_annotation(semantic_annotation=handle)

    @abstractmethod
    def joint_names(self, episode: RoboCasaEpisode) -> list[str]:
        """
        :param episode: The episode the task is performed in.
        :return: The names RoboCasa gives the joints to move.
        """

    def target_share(self, episode: RoboCasaEpisode) -> float:
        """
        :param episode: The episode the task is performed in.
        :return: The share of their travel the joints are moved to.
        """
        return self.share

    def joint_goals(self, episode: RoboCasaEpisode) -> list[JointGoal]:
        share = self.target_share(episode)
        return [
            JointGoal(name, episode.joints.world_position_at_share(name, share))
            for name in self.joint_names(episode)
        ]

    def solve(self, episode: RoboCasaEpisode) -> None:
        for goal in self.joint_goals(episode):
            self.move_the_joint(episode, goal=goal)

    def move_the_joint(self, episode: RoboCasaEpisode, *, goal: JointGoal) -> None:
        """
        Have the robot move a door, drawer or rack; its hand and wrist may brush the part
        and what lies in it.

        :param episode: The episode the task is performed in.
        :param goal: The joint moved and its position.
        """
        joint = episode.joints.connection(goal.joint_name)
        part = [
            body
            for body in episode.world.get_kinematic_structure_entities_of_branch(
                root=joint.child
            )
            if body in episode.world.bodies_with_collision
        ]
        part += episode.placement.objects_near(
            box=episode.bounds.of_branch(joint.child, rigidly_attached=True),
            besides=joint.child,
        )
        shut = episode.joints.world_position_at_share(goal.joint_name, 0.0)
        with episode.allowances.hand_and_wrist_may_touch(arm=episode.arm, bodies=part):
            if episode.physically_simulated and goal.world_position == shut:
                episode.push_shut(
                    joint_name=goal.joint_name,
                    world_position=goal.world_position,
                    push=ShuttingPush(
                        downward_tilt=self.downward_tilt,
                        longest_push=self.longest_push,
                    ),
                    share_left_to_push=self.share_left_to_push,
                    back_off_distance=self.back_off_distance,
                )
                return
            episode.operate(
                joint_name=goal.joint_name,
                world_position=goal.world_position,
                shortfall=self.shortfall,
                threshold=self.goal_threshold(episode, goal=goal),
                back_off_distance=self.back_off_distance,
            )

    def let_go(self, episode: RoboCasaEpisode, *, handled: Body) -> None:
        """
        Open the hand, back the base off and park the arms.

        :param episode: The episode the task is performed in.
        :param handled: The body the hand may hold and brush on its way.
        """
        hand = episode.arm.end_effector
        with episode.allowances.gripper_may_touch(
            episode.arm, episode.fixtures.bodies_around(handled)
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

    def goal_threshold(self, episode: RoboCasaEpisode, *, goal: JointGoal) -> float:
        """
        :param episode: The episode the task is performed in.
        :param goal: A joint moved and its position.
        :return: How close to its position the joint has to come.
        """
        if self.target_share(episode) == 0.0:
            return self.threshold
        joint = episode.joints.connection(goal.joint_name)
        return max(
            self.threshold,
            self.opening_threshold_share * episode.joints.travel_of(joint),
        )


@dataclass
class PushTask(RoboCasaAtomicTask, ABC):
    """
    A task accomplished by pushing a part of a fixture with the fingertips until the
    joint it hangs from stands at a position, such as a switch or a lever.
    """

    touch_tolerance: float = 0.01
    """
    See :attr:`RoboCasaAtomicTask.touch_tolerance`.
    """

    @abstractmethod
    def pushed_joint(self, episode: RoboCasaEpisode) -> JointGoal:
        """
        :param episode: The episode the task is performed in.
        :return: The joint pushed and the position it is pushed to.
        """

    def solve(self, episode: RoboCasaEpisode) -> None:
        goal = self.pushed_joint(episode)
        if not episode.physically_simulated:
            episode.push(goal.joint_name, goal.world_position)
            return
        self.pushing_down(episode, goal=goal).perform()

    def pushing_down(self, episode: RoboCasaEpisode, *, goal: JointGoal) -> PushDown:
        """
        :param episode: The physically simulated episode the task is performed in.
        :param goal: The joint pushed and the position it is pushed to.
        :return: How the part is pushed.
        """
        return PushDown(
            episode=episode,
            joint_name=goal.joint_name,
            goal_position=goal.world_position,
        )


@dataclass
class PressTask(RoboCasaAtomicTask, ABC):
    """
    A task accomplished by pressing a button RoboCasa senses by contact alone.
    """

    touch_tolerance: float = 0.01
    """
    See :attr:`RoboCasaAtomicTask.touch_tolerance`.
    """

    back_off_distance: float = 0.2
    """
    How far the base backs off after a failed press, in metres.
    """

    learned_presses: LearnedPresses = field(
        default_factory=lambda: LearnedPresses.from_an_open_side
    )
    """
    The ways the button is pressed in a physical simulation, one after another until the
    fingertips rest on it.
    """

    @abstractmethod
    def button_geom(self, episode: RoboCasaEpisode) -> str:
        """
        :param episode: The episode the task is performed in.
        :return: The name RoboCasa gives the geom of the button.
        """

    def solve(self, episode: RoboCasaEpisode) -> None:
        geom_name = self.button_geom(episode)
        if not episode.physically_simulated:
            episode.press(geom_name)
            return
        for parameters in self.learned_presses.presses:
            presser = ButtonPresser(
                episode=episode, geom_name=geom_name, parameters=parameters
            )
            if presser.clear_stand() is None:
                continue
            outcome = presser.press()
            if presser.button_was_touched:
                return
            logger.warning("Pressing %s failed: %s", geom_name, outcome.failure)
            episode.run([BackOffAction(distance=self.back_off_distance)])
        raise ButtonNotPressed(geom_name=geom_name)


@dataclass
class PickAndPlaceTask(RoboCasaAtomicTask, ABC):
    """
    A task accomplished by picking one of the task's objects up and putting it down
    somewhere RoboCasa asks for.
    """

    picked_object: RoboCasaObjectName = RoboCasaObjectName.OBJECT
    """
    The object moved.
    """

    retreat_distance: float = 0.1
    """
    How far above its spot the object is carried before it is lowered onto it, in
    metres.
    """

    @abstractmethod
    def spots(self, episode: RoboCasaEpisode) -> list[np.ndarray]:
        """
        :param episode: The episode the task is performed in, with the object in the
            gripper.
        :return: Where the middle of the object's underside may come to lie, best
            first.
        """

    def solve(self, episode: RoboCasaEpisode) -> None:
        graspable = episode.graspable(self.picked_object)
        episode.pick_up(graspable)
        episode.place(
            graspable, self.spots(episode), retreat_distance=self.retreat_distance
        )
