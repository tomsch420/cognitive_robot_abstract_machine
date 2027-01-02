"""
A PR2 performs RoboCasa's oven tasks (``kitchen_oven.py``): it turns the oven's
temperature knob and slides its rack, in layout 2, since layout 1 has no oven.
"""

from __future__ import annotations

from dataclasses import dataclass

from typing_extensions import TYPE_CHECKING

from experiments.robocasa_atomic_tasks.episode import RoboCasaEpisode
from experiments.robocasa_atomic_tasks.racks import SlideRackTask
from experiments.robocasa_atomic_tasks.robocasa_names import FixtureJointRole
from experiments.robocasa_atomic_tasks.tasks import JointGoal, JointGoalTask
from semantic_digital_twin.adapters.robocasa_dataset.mujoco_compat import (
    robocasa_version_assertions_relaxed,
)

with robocasa_version_assertions_relaxed():
    from robocasa.models.scenes.scene_registry import LayoutType

if TYPE_CHECKING:
    from robocasa.models.fixtures import Fixture

# %% the oven's tasks


@dataclass
class PreheatOven(JointGoalTask):
    """
    Turn the oven's temperature knob up.
    """

    layout: LayoutType = LayoutType.LAYOUT002

    temperature_share: float = 0.5
    """
    How far the temperature knob is turned, as a share of its range: RoboCasa counts the
    oven preheating from 0.25.
    """

    def joint_goals(self, episode: RoboCasaEpisode) -> list[JointGoal]:
        name = episode.environment.oven._joint_names[FixtureJointRole.TEMPERATURE]
        return [
            JointGoal(
                name,
                episode.joints.world_position_along_range(name, self.temperature_share),
            )
        ]


@dataclass(kw_only=True)
class SlideOvenRack(SlideRackTask):
    """
    Pull the oven's rack fully out, or push it fully in, as RoboCasa asks.
    """

    layout: LayoutType = LayoutType.LAYOUT002

    def fixture(self, *, episode: RoboCasaEpisode) -> Fixture:
        return episode.environment.oven

    def rack_joint_name(self, *, episode: RoboCasaEpisode) -> str:
        environment = episode.environment
        return episode.joints.rack_joint_name(environment.oven, environment.rack_level)
