"""
Tests for a live session: reports, named snapshots, performed cells and replaying them.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import pytest

from coraplex.plans.executors import PlanOutcome
from coraplex.plans.failures import PlanFailure
from experiments.live_session.cells import CellScript
from experiments.live_session.exceptions import (
    NoPerformedCellError,
    UnknownSnapshotError,
)
from experiments.live_session.session import (
    GoalState,
    SessionGoal,
    StepReport,
    StepStatus,
)

from .conftest import PendulumSession

# %% reports


def test_a_report_shows_its_label_and_status(
    pendulum_session: PendulumSession, capsys: pytest.CaptureFixture[str]
):
    report = pendulum_session.session.report(label="looked")

    assert capsys.readouterr().out == f"{report.to_line()}\n"


def test_a_report_line_aligns_the_status_after_the_label():
    report = StepReport(label="looked", outcome=None)

    assert report.to_line() == f"{'looked':<34} {StepStatus.NO_PLAN}"


@pytest.mark.parametrize(
    "outcome, status",
    [
        (None, StepStatus.NO_PLAN),
        (PlanOutcome(), StepStatus.SUCCEEDED),
        (PlanOutcome(failure=PlanFailure()), PlanFailure.__name__),
    ],
)
def test_a_report_tells_how_its_plan_ended(
    pendulum_session: PendulumSession, outcome: PlanOutcome | None, status: str
):
    report = pendulum_session.session.report(label="ran", outcome=outcome)

    assert report.status == status


# %% goals


@dataclass(kw_only=True)
class HingeSwungPast(SessionGoal):
    """
    A goal reached while a pendulum's hinge stands past a position.
    """

    pendulum_session: PendulumSession
    """
    The session driving the pendulum.
    """

    position: float
    """
    The position the hinge has to stand past.
    """

    @property
    def description(self) -> str:
        return f"swing the hinge past {self.position} rad"

    def is_reached(self) -> bool:
        return self.pendulum_session.hinge_position > self.position


def test_a_report_line_ends_with_the_goals_state():
    report = StepReport(label="looked", outcome=None, goal_state=GoalState.OPEN)

    assert report.to_line() == (
        f"{f'{report.label:<34} {StepStatus.NO_PLAN}':<69} {GoalState.OPEN}"
    )


def test_a_report_without_a_goal_says_nothing_of_one(
    pendulum_session: PendulumSession,
):
    report = pendulum_session.session.report(label="looked")

    assert report.goal_state is GoalState.NO_GOAL


def test_a_report_tells_whether_the_goal_is_reached_after_the_cell(
    pendulum_session: PendulumSession, swing_the_hinge_script: Path
):
    session = pendulum_session.session
    session.goal = HingeSwungPast(pendulum_session=pendulum_session, position=0.25)
    cells = CellScript.from_file(path=swing_the_hinge_script).cells
    before = session.report(label="before swinging").goal_state

    for cell in cells:
        session.perform(cell=cell, namespace=pendulum_session.namespace)

    assert (before, [cell.reports[0].goal_state for cell in session.history]) == (
        GoalState.OPEN,
        [GoalState.REACHED, GoalState.OPEN],
    )


# %% named snapshots


def test_restoring_a_named_snapshot_puts_the_hinge_back(
    pendulum_session: PendulumSession, swing_the_hinge_script: Path
):
    session = pendulum_session.session
    [swing, swing_back] = CellScript.from_file(path=swing_the_hinge_script).cells
    session.perform(cell=swing, namespace=pendulum_session.namespace)
    session.take_snapshot(name="swung")
    position_when_swung = pendulum_session.hinge_position
    session.perform(cell=swing_back, namespace=pendulum_session.namespace)

    session.restore_snapshot(name="swung")

    assert pendulum_session.hinge_position == position_when_swung


def test_restoring_an_unknown_snapshot_is_refused(pendulum_session: PendulumSession):
    with pytest.raises(UnknownSnapshotError):
        pendulum_session.session.restore_snapshot(name="never taken")


# %% performing cells


def test_a_performed_cell_is_kept_with_its_reports(
    pendulum_session: PendulumSession, swing_the_hinge_script: Path
):
    session = pendulum_session.session
    [swing, _] = CellScript.from_file(path=swing_the_hinge_script).cells

    session.perform(cell=swing, namespace=pendulum_session.namespace)

    [performed] = session.history
    assert performed.cell == swing
    assert performed.finished
    assert [report.label for report in performed.reports] == ["swung to half a radian"]


def test_a_cell_is_performed_in_the_namespace_it_is_given(
    pendulum_session: PendulumSession, swing_the_hinge_script: Path
):
    [swing, _] = CellScript.from_file(path=swing_the_hinge_script).cells

    pendulum_session.session.perform(cell=swing, namespace=pendulum_session.namespace)

    assert pendulum_session.namespace["swung_to"] == pendulum_session.hinge_position


def test_a_cell_that_raises_is_kept_unfinished(
    pendulum_session: PendulumSession, divide_by_zero_script: Path
):
    session = pendulum_session.session
    [divide] = CellScript.from_file(path=divide_by_zero_script).cells

    with pytest.raises(ZeroDivisionError):
        session.perform(cell=divide, namespace=pendulum_session.namespace)

    [performed] = session.history
    assert not performed.finished
    assert [report.label for report in performed.reports] == ["about to divide"]


# %% going back and replaying


def test_reverting_the_last_cell_returns_to_the_moment_before_it(
    pendulum_session: PendulumSession, swing_the_hinge_script: Path
):
    session = pendulum_session.session
    [swing, swing_back] = CellScript.from_file(path=swing_the_hinge_script).cells
    session.perform(cell=swing, namespace=pendulum_session.namespace)
    position_after_the_first_cell = pendulum_session.hinge_position
    session.perform(cell=swing_back, namespace=pendulum_session.namespace)

    reverted = session.revert_last_cell()

    assert reverted == swing_back
    assert pendulum_session.hinge_position == position_after_the_first_cell
    assert [performed.cell for performed in session.history] == [swing]


def test_replaying_the_cells_ends_where_they_ended_before(
    pendulum_session: PendulumSession, swing_the_hinge_script: Path
):
    session = pendulum_session.session
    cells = CellScript.from_file(path=swing_the_hinge_script).cells
    for cell in cells:
        session.perform(cell=cell, namespace=pendulum_session.namespace)
    position_after_the_cells = pendulum_session.hinge_position

    session.replay(first_cell=0, namespace=pendulum_session.namespace)

    assert pendulum_session.hinge_position == pytest.approx(
        position_after_the_cells, abs=1e-9
    )
    assert [performed.cell for performed in session.history] == cells


def test_replaying_from_a_cell_that_was_never_performed_is_refused(
    pendulum_session: PendulumSession,
):
    with pytest.raises(NoPerformedCellError):
        pendulum_session.session.replay(
            first_cell=0, namespace=pendulum_session.namespace
        )
