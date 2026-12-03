"""
What a check of the atomic tasks and of their test suite contributes to the RoboCasa
goal board, and how far the trial campaigns have got.

The board keeps one document of every task's results per environment, one of the last
check and one of the campaigns; the dictionaries built here are written into them.
"""

from __future__ import annotations

import xml.etree.ElementTree as ElementTree
from dataclasses import asdict, dataclass
from datetime import datetime
from enum import StrEnum
from pathlib import Path

from sqlalchemy import func, inspect, select, table, column

from experiments.robocasa_atomic_tasks.task_processes import TaskOutcome
from krrood.ormatic.utils import create_engine

# %% the status of a task


class BoardStatus(StrEnum):
    """
    How well a task is solved in one environment, as the board shows it.
    """

    SOLVED = "solved"
    """
    Every run of the check accomplished the task.
    """

    PARTLY = "partly"
    """
    Some runs of the check accomplished the task.
    """

    FAILED = "failed"
    """
    No run of the check accomplished the task.
    """


@dataclass(kw_only=True)
class CheckedRevision:
    """
    The code a check ran and when.
    """

    commit: str
    """
    The commit the check ran at.
    """

    date: str
    """
    The day the check ran, as ``YYYY-MM-DD``.
    """


# %% one task


@dataclass(kw_only=True)
class TaskCheck:
    """
    The runs of one task in a check, one per seed.
    """

    task: str
    """
    The name of the task.
    """

    outcomes: list[TaskOutcome]
    """
    How each run ended.
    """

    @property
    def status(self) -> BoardStatus:
        """
        Solved if every run succeeded, partly if some did, failed if none did.
        """
        succeeded = sum(outcome.succeeded for outcome in self.outcomes)
        if succeeded == len(self.outcomes):
            return BoardStatus.SOLVED
        if succeeded:
            return BoardStatus.PARTLY
        return BoardStatus.FAILED

    def board_result(self, *, revision: CheckedRevision) -> dict:
        """
        :param revision: The code the check ran.
        :return: The task's result in the board's environment: its status and the
            check that found it, leaving the action and note the board keeps untouched.
        """
        return {
            "status": self.status.value,
            "checked": {
                **asdict(revision),
                "seeds": [outcome.seed for outcome in self.outcomes],
                "succeeded": sum(outcome.succeeded for outcome in self.outcomes),
                "failures": [
                    f"seed {outcome.seed}: {outcome.failure_line() or f'exit status {outcome.exit_status}'}"
                    for outcome in self.outcomes
                    if not outcome.succeeded
                ],
            },
        }


# %% the test suite


@dataclass(kw_only=True)
class PytestRunOutcome:
    """
    How a run of the tasks' test suite ended.
    """

    passed: int
    """
    How many tests passed.
    """

    skipped: int
    """
    How many tests were skipped.
    """

    failed: list[str]
    """
    The node ids of the tests that failed or raised an error.
    """

    @classmethod
    def from_junit_xml(cls, path: Path) -> PytestRunOutcome:
        """
        :param path: A JUnit XML report, as pytest writes it with ``--junitxml``.
        :return: How the run it reports ended.
        """
        test_cases = ElementTree.parse(path).getroot().iter("testcase")
        passed, skipped, failed = 0, 0, []
        for test_case in test_cases:
            if test_case.find("skipped") is not None:
                skipped += 1
            elif (
                test_case.find("failure") is not None
                or test_case.find("error") is not None
            ):
                failed.append(f"{test_case.get('classname')}::{test_case.get('name')}")
            else:
                passed += 1
        return cls(passed=passed, skipped=skipped, failed=failed)


# %% a whole check


@dataclass(kw_only=True)
class BoardCheck:
    """
    A check of every task in one environment of the board and of the test suite.
    """

    environment: str
    """
    The board's identifier of the environment, such as ``panda-physics``.
    """

    revision: CheckedRevision
    """
    The code the check ran.
    """

    task_checks: list[TaskCheck]
    """
    The runs of every task.
    """

    test_suite: PytestRunOutcome | None
    """
    How the test suite ended; ``None`` if the check did not run it.
    """

    def board_state_update(self) -> dict:
        """
        :return: The fields of the board's ``board/state`` document this check updates,
            to be merged into it.
        """
        return {
            "envs": {
                self.environment: {
                    "date": self.revision.date,
                    "source": f"check_task_board.py at {self.revision.commit}",
                }
            },
            "goals": {
                task_check.task: {
                    "results": {
                        self.environment: task_check.board_result(
                            revision=self.revision
                        )
                    }
                }
                for task_check in self.task_checks
            },
        }

    def board_checks_document(self) -> dict:
        """
        :return: The board's ``board/checks`` document: the last check and how its test
            suite ended.
        """
        return {
            **asdict(self.revision),
            "environment": self.environment,
            "solved": sum(
                check.status is BoardStatus.SOLVED for check in self.task_checks
            ),
            "partly": sum(
                check.status is BoardStatus.PARTLY for check in self.task_checks
            ),
            "tasks": len(self.task_checks),
            "tests": None if self.test_suite is None else asdict(self.test_suite),
        }


# %% campaigns


@dataclass(kw_only=True)
class CampaignProgress:
    """
    How far a trial campaign kept in a database has got.
    """

    database: Path
    """
    The database the campaign keeps its trials in.
    """

    trials: int
    """
    How many trials the database holds.
    """

    succeeded: int
    """
    How many of them succeeded.
    """

    last_change: str
    """
    When the database last changed, as ``YYYY-MM-DD HH:MM``.
    """

    @classmethod
    def from_database(cls, path: Path) -> CampaignProgress | None:
        """
        :param path: A SQLite database.
        :return: The progress of the campaign whose trials it keeps; ``None`` if it
            keeps no trial, a row of a table with a ``succeeded`` column.
        """
        engine = create_engine(f"sqlite:///{path}")
        inspector = inspect(engine)
        trial_tables = [
            name
            for name in inspector.get_table_names()
            if "succeeded"
            in {table_column["name"] for table_column in inspector.get_columns(name)}
        ]
        trials, succeeded = 0, 0
        with engine.connect() as connection:
            for name in trial_tables:
                trial_table = table(name, column("succeeded"))
                count, successes = connection.execute(
                    select(func.count(), func.sum(trial_table.c.succeeded))
                ).one()
                trials += count
                succeeded += successes or 0
        engine.dispose()
        if not trials:
            return None
        return cls(
            database=path,
            trials=trials,
            succeeded=succeeded,
            last_change=datetime.fromtimestamp(path.stat().st_mtime).strftime(
                "%Y-%m-%d %H:%M"
            ),
        )

    def board_entry(self) -> dict:
        """
        :return: The campaign as the board's ``board/campaigns`` document lists it.
        """
        return {
            "database": str(self.database),
            "trials": self.trials,
            "succeeded": self.succeeded,
            "last_change": self.last_change,
        }
