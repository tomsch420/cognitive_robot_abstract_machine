"""
A gripper that is a point, lifting a cube off a table, to run manipulation campaigns on
without a simulation.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from experiments.structure_campaigns.robosuite_primitives.primitives import (
    ManipulationEnvironment,
)
from experiments.structure_campaigns.robosuite_primitives.trials import (
    ManipulationPerformer,
)

# %% an episode


@dataclass(kw_only=True)
class PointGripperEpisode(ManipulationEnvironment):
    """
    A point gripper that reaches every target at once and carries the cube once it
    closes near it; released, the cube drops back to the table at height ``0``.
    """

    cube_position: np.ndarray
    """
    Where the centre of the cube is.
    """

    gripper_position: np.ndarray = field(
        default_factory=lambda: np.array([0.0, 0.0, 0.3])
    )
    """
    Where the gripper is.
    """

    holds_cube: bool = False
    """
    Whether the gripper carries the cube.
    """

    grasp_tolerance: float = 0.015
    """
    How close to the centre of the cube the gripper closes on it.
    """

    lifting_height: float = 0.04
    """
    How high the cube is lifted, at least, when the task is done.
    """

    number_of_motions: int = 0
    """
    How many times the gripper moved, opened or closed.
    """

    @property
    def end_effector_position(self) -> np.ndarray:
        return self.gripper_position

    @property
    def reference_position(self) -> np.ndarray:
        return self.cube_position

    @property
    def task_succeeded(self) -> bool:
        return self.holds_cube and self.cube_position[2] >= self.lifting_height

    @property
    def elapsed_time(self) -> float:
        return 0.5 * self.number_of_motions

    def move_end_effector_to(self, *, target: np.ndarray, speed: float) -> None:
        self.gripper_position = np.array(target, dtype=float)
        if self.holds_cube:
            self.cube_position = self.gripper_position.copy()
        self.number_of_motions += 1

    def hold_still(self) -> None:
        self.number_of_motions += 1

    def close_gripper(self) -> None:
        self.holds_cube = (
            np.linalg.norm(self.gripper_position - self.cube_position)
            <= self.grasp_tolerance
        )
        self.number_of_motions += 1

    def open_gripper(self) -> None:
        if self.holds_cube:
            self.cube_position = np.array([*self.cube_position[:2], 0.0])
        self.holds_cube = False
        self.number_of_motions += 1


# %% performing manipulations


@dataclass(kw_only=True)
class PointGripperLifting(ManipulationPerformer):
    """
    Lifts the cube, placed anew within a few centimetres of the origin every episode.
    """

    generator: np.random.Generator = field(init=False)
    """
    Places the cubes, seeded by :attr:`seed`.
    """

    def __post_init__(self) -> None:
        self.generator = np.random.default_rng(self.seed)

    def start_episode(self) -> PointGripperEpisode:
        return PointGripperEpisode(
            cube_position=np.array([*self.generator.uniform(-0.02, 0.02, size=2), 0.0])
        )
