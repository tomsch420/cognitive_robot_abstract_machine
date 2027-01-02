"""
A PR2 performs RoboCasa's stand mixer tasks (``kitchen_stand_mixer.py``): it tilts the
mixer's head up or down by taking hold of it.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from experiments.robocasa_atomic_tasks.episode import RoboCasaEpisode
from experiments.robocasa_atomic_tasks.push_down import PushDown, PushOverAndDown
from experiments.robocasa_atomic_tasks.robocasa_names import FixtureJointRole
from experiments.robocasa_atomic_tasks.tasks import DoorShareTask

# %% the mixer's head


@dataclass
class OpenStandMixerHead(DoorShareTask):
    """
    Tilt the stand mixer's head fully up.
    """

    def joint_names(self, episode: RoboCasaEpisode) -> list[str]:
        return [episode.environment.stand_mixer._joint_names[FixtureJointRole.HEAD]]


@dataclass
class CloseStandMixerHead(OpenStandMixerHead):
    """
    Tilt the raised head of the stand mixer back down.
    """

    share: float = 0.0

    def solve(self, episode: RoboCasaEpisode) -> None:
        """
        Differs from :meth:`DoorShareTask.solve` in pushing the head over from behind
        and then down when the episode is simulated physically.
        """
        if not episode.physically_simulated:
            super().solve(episode)
            return
        [goal] = self.joint_goals(episode)
        PushOverAndDown(
            pushing_down=PushDown(
                episode=episode,
                joint_name=goal.joint_name,
                goal_position=goal.world_position,
                depth_on_the_part=math.inf,
                goal_share=0.995,
            ),
            distance_behind_the_part=0.11,
            pushing_distance=0.28,
        ).perform()
