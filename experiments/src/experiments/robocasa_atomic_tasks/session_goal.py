"""
The goal of a live session in which a robot performs one of RoboCasa's atomic tasks.
"""

from __future__ import annotations

from dataclasses import dataclass

from experiments.live_session.session import SessionGoal
from experiments.robocasa_atomic_tasks.episode import RoboCasaEpisode

# %% the task's goal


@dataclass(kw_only=True)
class RoboCasaTaskGoal(SessionGoal):
    """
    The RoboCasa task of an episode, reached when RoboCasa's own success check finds it
    accomplished.
    """

    episode: RoboCasaEpisode
    """
    The episode the task is performed in.
    """

    @property
    def description(self) -> str:
        return self.episode.task.instruction

    def is_reached(self) -> bool:
        return self.episode.judge.pass_judgement().accomplished
