"""
What a check of the tasks and the test suite contributes to the goal board, and how far
the trial campaigns have got.
"""

from __future__ import annotations

from pathlib import Path

import pytest
from sqlalchemy import Boolean, Column, Integer, MetaData, Table, insert

from experiments.robocasa_atomic_tasks.task_board import (
    BoardCheck,
    BoardStatus,
    CampaignProgress,
    CheckedRevision,
    PytestRunOutcome,
    TaskCheck,
)
from experiments.robocasa_atomic_tasks.task_processes import TaskOutcome
from krrood.ormatic.utils import create_engine

# %% outcomes

task_board_files = Path(__file__).with_name("task_board_files")

revision = CheckedRevision(commit="a3f5035c26", date="2026-12-03")


def outcome(*, seed: int, succeeded: bool) -> TaskOutcome:
    """
    :param seed: The seed of the run.
    :param succeeded: Whether it succeeded.
    :return: An outcome of a run of OpenOven whose log is the failed task's log.
    """
    return TaskOutcome(
        task="OpenOven",
        seed=seed,
        succeeded=succeeded,
        seconds=60,
        exit_status=0 if succeeded else 1,
        log=task_board_files / "failed_task.log",
    )


@pytest.mark.parametrize(
    "successes, status",
    [
        ([True, True], BoardStatus.SOLVED),
        ([True, False], BoardStatus.PARTLY),
        ([False, False], BoardStatus.FAILED),
    ],
)
def test_the_status_of_a_task_counts_its_successful_runs(successes, status):
    check = TaskCheck(
        task="OpenOven",
        outcomes=[
            outcome(seed=seed, succeeded=succeeded)
            for seed, succeeded in enumerate(successes)
        ],
    )

    assert check.status is status


def test_a_failed_run_names_the_last_exception_of_its_log():
    assert outcome(seed=0, succeeded=False).failure_line() == (
        "coraplex.plans.failures.MotionViolatedCollisionAvoidance: Violated collision "
        "constraints:"
    )


def test_a_board_result_records_the_check_without_touching_the_action_or_note():
    check = TaskCheck(
        task="OpenOven",
        outcomes=[outcome(seed=0, succeeded=True), outcome(seed=1, succeeded=False)],
    )

    assert check.board_result(revision=revision) == {
        "status": BoardStatus.PARTLY.value,
        "checked": {
            "commit": revision.commit,
            "date": revision.date,
            "seeds": [0, 1],
            "succeeded": 1,
            "failures": [f"seed 1: {outcome(seed=1, succeeded=False).failure_line()}"],
        },
    }


# %% the test suite


def test_a_junit_report_is_read_as_passed_skipped_and_failed_tests():
    assert PytestRunOutcome.from_junit_xml(
        task_board_files / "tests.xml"
    ) == PytestRunOutcome(
        passed=2,
        skipped=1,
        failed=[
            "test_sink_actions::test_the_water_runs",
            "test_judge::test_a_judgement",
        ],
    )


def test_a_board_check_updates_the_environment_and_every_task_checked():
    task_check = TaskCheck(task="OpenOven", outcomes=[outcome(seed=0, succeeded=True)])
    check = BoardCheck(
        environment="panda-physics",
        revision=revision,
        task_checks=[task_check],
        test_suite=None,
    )

    update = check.board_state_update()

    assert (
        list(update["envs"]),
        update["envs"]["panda-physics"]["date"],
        update["goals"],
    ) == (
        ["panda-physics"],
        revision.date,
        {
            "OpenOven": {
                "results": {"panda-physics": task_check.board_result(revision=revision)}
            }
        },
    )


# %% campaigns


def database_with_trials(path: Path, successes: list[bool]) -> Path:
    """
    :param path: Where to create the database.
    :param successes: Whether each trial kept in it succeeded.
    :return: The database, with an empty table of trials of another kind next to the
        table holding the trials, as every database of the experiments has.
    """
    engine = create_engine(f"sqlite:///{path}")
    metadata = MetaData()
    trials = Table(
        "OvenRackTrialDAO",
        metadata,
        Column("database_id", Integer, primary_key=True),
        Column("succeeded", Boolean),
    )
    Table(
        "OpenOvenDoorTrialDAO",
        metadata,
        Column("database_id", Integer, primary_key=True),
        Column("succeeded", Boolean),
    )
    metadata.create_all(engine)
    if successes:
        with engine.begin() as connection:
            connection.execute(
                insert(trials), [{"succeeded": value} for value in successes]
            )
    engine.dispose()
    return path


def test_a_campaign_counts_the_trials_and_successes_of_its_database(tmp_path):
    database = database_with_trials(tmp_path / "campaign.sqlite", [True, False, True])

    progress = CampaignProgress.from_database(database)

    assert (progress.trials, progress.succeeded) == (3, 2)


def test_a_database_without_trials_is_no_campaign(tmp_path):
    database = database_with_trials(tmp_path / "runs.sqlite", [])

    assert CampaignProgress.from_database(database) is None
