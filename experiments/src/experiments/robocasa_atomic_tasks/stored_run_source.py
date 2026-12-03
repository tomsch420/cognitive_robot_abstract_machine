"""
The stored runs of the atomic tasks as a viewer that replays stored runs, such as
cramera's ``cramera-replay-run``, reads them: listed from a database and read back
together with an episode composed anew in the kitchen each was performed in.
"""

from __future__ import annotations

from dataclasses import dataclass

from experiments.robocasa_atomic_tasks.catalogue import TaskModule
from experiments.robocasa_atomic_tasks.stored_runs import StoredTaskRun
from experiments.robocasa_atomic_tasks.task_run_database import (
    StoredRunListing,
    TaskRunDatabase,
)
from krrood.patterns.called_positionally import called_positionally
from semantic_digital_twin.robots.robot_parts import AbstractRobot
from semantic_digital_twin.world import World

# %% a run read back for replaying


@dataclass(kw_only=True)
class ReplayableTaskRun:
    """
    A stored run with the world it is replayed in.
    """

    world: World
    """
    The world of an episode composed with the layout, style, seed and robot of the run.
    """

    robot: AbstractRobot
    """
    The robot that performed the run, in :attr:`world`.
    """

    states: StoredTaskRun
    """
    The run, whose degrees of freedom and moments are the states the world moved
    through.
    """


# %% the source


@dataclass(kw_only=True)
class StoredTaskRunSource:
    """
    Lists the runs a task run database holds and reads one back for replaying.

    Registered under the entry point group ``cramera.stored_runs``, whose viewer calls
    its methods with positional arguments.
    """

    @called_positionally
    def stored_runs(self, uri: str) -> list[StoredRunListing]:
        """
        :param uri: The URI of a task run database.
        :return: Every run the database holds.
        """
        return TaskRunDatabase.connect(uri).stored_run_listings()

    @called_positionally
    def replayable_run(self, uri: str, identifier: str) -> ReplayableTaskRun:
        """
        :param uri: The URI of a task run database.
        :param identifier: The identifier of one of the runs :meth:`stored_runs` lists.
        :return: The run, with the world of an episode composed as it was performed.
        :raises UnknownStoredRunIdentifier: If no stored run has the identifier.
        """
        run = TaskRunDatabase.connect(uri).stored_run(identifier=identifier)
        episode = TaskModule.tasks_by_name[run.task](
            layout=run.layout, style=run.style, seed=run.seed, robot=run.robot
        ).compose()
        return ReplayableTaskRun(world=episode.world, robot=episode.robot, states=run)
