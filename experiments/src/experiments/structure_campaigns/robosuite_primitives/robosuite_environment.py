"""
The primitives performed by a Panda arm in robosuite, moved by its operational space
controller, on robosuite's Lift, Stack and Door tasks.
"""

from __future__ import annotations

import enum
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from functools import cached_property

import numpy as np
import robosuite
from robosuite.controllers import load_composite_controller_config
from robosuite.environments.manipulation.manipulation_env import ManipulationEnv
from typing_extensions import Any

from krrood.patterns.classproperty import classproperty

from experiments.structure_campaigns.robosuite_primitives.primitives import (
    ManipulationEnvironment,
)
from experiments.structure_campaigns.robosuite_primitives.trials import (
    ManipulationPerformer,
)

# %% the robot and its controller


class RobotModel(enum.StrEnum):
    """
    The robots robosuite builds an arm from that the primitives were tried with.
    """

    PANDA = "Panda"
    """
    Franka Emika's Panda.
    """


class ControllerConfiguration(enum.StrEnum):
    """
    The robosuite controller configurations the primitives were tried with.
    """

    BASIC = "BASIC"
    """
    The configuration whose arm part is the operational space controller of the end
    effector's pose.
    """


# %% the tasks


class ObservationKey(enum.StrEnum):
    """
    The entries of a robosuite observation the primitives read.
    """

    END_EFFECTOR_POSITION = "robot0_eef_pos"
    """
    Where the gripper is.
    """

    CUBE_POSITION = "cube_pos"
    """
    Where the cube of the Lift task is.
    """

    CUBE_A_POSITION = "cubeA_pos"
    """
    Where the cube the Stack task stacks is.
    """

    CUBE_B_POSITION = "cubeB_pos"
    """
    Where the cube the Stack task stacks on is.
    """

    HANDLE_POSITION = "handle_pos"
    """
    Where the handle of the Door task is.
    """


@dataclass(kw_only=True)
class RobosuiteTask(ABC):
    """
    A robosuite task, with the point the gripper is positioned relative to.
    """

    @classproperty
    @abstractmethod
    def environment_name(cls) -> str:
        """
        The name robosuite registers the task's environment under.
        """

    @property
    def environment_options(self) -> dict[str, Any]:
        """
        The options the task's environment is made with besides the common ones; none by
        default.
        """
        return {}

    @abstractmethod
    def reference_position(
        self, *, environment: ManipulationEnv, observation: dict[str, np.ndarray]
    ) -> np.ndarray:
        """
        :param environment: An episode of the task.
        :param observation: What the episode observed last.
        :return: The point the gripper is positioned relative to now.
        """


@dataclass(kw_only=True)
class LiftTask(RobosuiteTask):
    """
    Lifting a cube off the table; the gripper is positioned relative to the cube.
    """

    @classproperty
    def environment_name(cls) -> str:
        return "Lift"

    def reference_position(
        self, *, environment: ManipulationEnv, observation: dict[str, np.ndarray]
    ) -> np.ndarray:
        return observation[ObservationKey.CUBE_POSITION]


@dataclass(kw_only=True)
class StackTask(RobosuiteTask):
    """
    Stacking cube A on cube B; the gripper is positioned relative to cube A, and to the
    top of cube B once it holds cube A.
    """

    stacking_height: float = 0.05
    """
    How far above the centre of cube B the gripper puts cube A down, in metres.
    """

    @classproperty
    def environment_name(cls) -> str:
        return "Stack"

    def reference_position(
        self, *, environment: ManipulationEnv, observation: dict[str, np.ndarray]
    ) -> np.ndarray:
        if environment._check_grasp(
            gripper=environment.robots[0].gripper, object_geoms=environment.cubeA
        ):
            return observation[ObservationKey.CUBE_B_POSITION] + np.array(
                [0.0, 0.0, self.stacking_height]
            )
        return observation[ObservationKey.CUBE_A_POSITION]


@dataclass(kw_only=True)
class DoorTask(RobosuiteTask):
    """
    Opening a door without a latch; the gripper is positioned relative to the handle.
    """

    @classproperty
    def environment_name(cls) -> str:
        return "Door"

    @property
    def environment_options(self) -> dict[str, Any]:
        return {"use_latch": False}

    def reference_position(
        self, *, environment: ManipulationEnv, observation: dict[str, np.ndarray]
    ) -> np.ndarray:
        return observation[ObservationKey.HANDLE_POSITION]


# %% an episode


@dataclass(kw_only=True)
class RobosuiteEpisode(ManipulationEnvironment):
    """
    One episode of a robosuite task; the gripper moves by end effector position steps of
    the operational space controller, keeping its orientation.
    """

    environment: ManipulationEnv
    """
    The robosuite environment, reset to start the episode.
    """

    task: RobosuiteTask
    """
    The task the environment runs.
    """

    observation: dict[str, np.ndarray]
    """
    What the environment observed last.
    """

    gripper_command: float = -1.0
    """
    What the gripper is commanded to every control step: ``-1`` open, ``1`` closed.
    """

    largest_motion: float = 0.05
    """
    How far the controller moves the end effector in one control step at most, in
    metres; robosuite's default for its operational space controller.
    """

    position_tolerance: float = 0.005
    """
    How close to its target the end effector counts as there, in metres.
    """

    maximum_control_steps_per_motion: int = 40
    """
    How many control steps a motion takes at most.
    """

    gripper_control_steps: int = 12
    """
    How many control steps opening or closing the gripper takes.
    """

    resting_control_steps: int = 10
    """
    How many control steps the gripper holds still at the end of the episode.
    """

    @property
    def end_effector_position(self) -> np.ndarray:
        return self.observation[ObservationKey.END_EFFECTOR_POSITION]

    @property
    def reference_position(self) -> np.ndarray:
        return self.task.reference_position(
            environment=self.environment, observation=self.observation
        )

    @property
    def task_succeeded(self) -> bool:
        return bool(self.environment._check_success())

    @property
    def elapsed_time(self) -> float:
        return self.environment.timestep * self.environment.control_timestep

    def move_end_effector_to(self, *, target: np.ndarray, speed: float) -> None:
        for _ in range(self.maximum_control_steps_per_motion):
            displacement = target - self.end_effector_position
            if np.linalg.norm(displacement) < self.position_tolerance:
                return
            self.step(
                end_effector_motion=np.clip(
                    displacement / self.largest_motion, -speed, speed
                )
            )

    def close_gripper(self) -> None:
        self.command_gripper(gripper_command=1.0)

    def open_gripper(self) -> None:
        self.command_gripper(gripper_command=-1.0)

    def hold_still(self) -> None:
        for _ in range(self.resting_control_steps):
            self.step(end_effector_motion=np.zeros(3))

    def command_gripper(self, *, gripper_command: float) -> None:
        """
        Commands the gripper and holds the end effector still while it opens or closes.

        :param gripper_command: ``-1`` to open, ``1`` to close.
        """
        self.gripper_command = gripper_command
        for _ in range(self.gripper_control_steps):
            self.step(end_effector_motion=np.zeros(3))

    def step(self, *, end_effector_motion: np.ndarray) -> None:
        """
        Runs one control step.

        :param end_effector_motion: The end effector's motion along the world's axes, as
            shares of :attr:`largest_motion`.
        """
        self.observation, *_ = self.environment.step(
            np.concatenate([end_effector_motion, np.zeros(3), [self.gripper_command]])
        )


# %% performing manipulations


@dataclass(kw_only=True)
class RobosuiteManipulation(ManipulationPerformer):
    """
    Performs manipulations with a Panda arm in a robosuite task, every episode starting
    with the task's objects placed anew.
    """

    task: RobosuiteTask = field(default_factory=LiftTask)
    """
    The task.
    """

    robot: RobotModel = RobotModel.PANDA
    """
    The robot robosuite builds the arm from.
    """

    controller: ControllerConfiguration = ControllerConfiguration.BASIC
    """
    The robosuite controller configuration.
    """

    control_frequency: int = 20
    """
    How many control steps a simulated second has.
    """

    horizon: int = 10_000
    """
    How many control steps an episode may take before robosuite ends it; more than any
    sequence of primitives takes.
    """

    @cached_property
    def environment(self) -> ManipulationEnv:
        """
        The robosuite environment, made once.
        """
        return robosuite.make(
            self.task.environment_name,
            robots=self.robot,
            controller_configs=load_composite_controller_config(
                controller=self.controller
            ),
            has_renderer=False,
            has_offscreen_renderer=False,
            use_camera_obs=False,
            control_freq=self.control_frequency,
            horizon=self.horizon,
            seed=self.seed,
            **self.task.environment_options,
        )

    def start_episode(self) -> RobosuiteEpisode:
        return RobosuiteEpisode(
            environment=self.environment,
            task=self.task,
            observation=self.environment.reset(),
        )
