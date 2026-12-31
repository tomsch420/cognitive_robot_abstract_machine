"""
Trials of the PandaOmron turning a stove's knob that vary the steps it takes.
"""

from __future__ import annotations

from collections import Counter
from pathlib import Path

import numpy as np
import pytest

from experiments.robocasa_atomic_tasks.knob_turning import ReachTheKnob, TurnTheKnob
from experiments.robocasa_atomic_tasks.stove_knob_trials import (
    ChangedScripts,
    KnobMeasurements,
    KnobParametersWithSteps,
    KnobStructureSpace,
    KnobTrial,
    KnobTrialsInADatabase,
    ScriptChange,
)

# %% the first trials


@pytest.fixture(scope="module")
def drawn_trials() -> list[KnobParametersWithSteps]:
    """
    Parameters of trials whose steps are changed from those of the task's solution.
    """
    return ChangedScripts(number_of_draws=40).parameters_to_try()


def test_a_share_of_the_first_trials_keeps_the_script(
    drawn_trials: list[KnobParametersWithSteps],
):
    script = ChangedScripts().script

    unchanged = [
        trial
        for trial in drawn_trials[:: len(ScriptChange)]
        if tuple(type(step) for step in trial.steps) == script
    ]

    assert len(unchanged) == len(drawn_trials) / len(ScriptChange)


@pytest.mark.parametrize(
    "change, difference",
    [
        (ScriptChange.NOTHING, 0),
        (ScriptChange.STEP_DROPPED, -1),
        (ScriptChange.STEP_ADDED, 1),
        (ScriptChange.NEIGHBOURS_SWAPPED, 0),
        (ScriptChange.TURN_REPEATED, 5),
    ],
)
def test_a_change_adds_or_drops_as_many_steps_as_it_says(
    change: ScriptChange, difference: int
):
    source = ChangedScripts()

    changed = source.changed_script(change=change, generator=np.random.default_rng(0))

    assert len(changed) - len(source.script) == difference


def test_swapping_neighbours_keeps_the_kinds_of_step():
    source = ChangedScripts()

    changed = source.changed_script(
        change=ScriptChange.NEIGHBOURS_SWAPPED, generator=np.random.default_rng(0)
    )

    assert Counter(changed) == Counter(source.script)
    assert changed != source.script


def test_the_parameters_of_the_steps_lie_within_the_space(
    drawn_trials: list[KnobParametersWithSteps],
):
    space = KnobStructureSpace()
    steps = [step for trial in drawn_trials for step in trial.steps]

    for step in steps:
        if isinstance(step, ReachTheKnob):
            assert space.clearance.lower <= step.clearance < space.clearance.upper
        if isinstance(step, TurnTheKnob):
            bounds = space.share_of_the_way
            assert bounds.lower <= step.share_of_the_way < bounds.upper


# %% keeping the trials


def test_a_kept_trial_is_read_back_with_its_steps_in_order(
    drawn_trials: list[KnobParametersWithSteps], tmp_path: Path
):
    store = KnobTrialsInADatabase(
        database_url=f"sqlite:///{tmp_path / 'trials.sqlite'}"
    )
    store.prepare()
    trial = KnobTrial(
        parameters=drawn_trials[0].trial_parameters,
        steps=drawn_trials[0].steps,
        measurements=KnobMeasurements(
            seed=3,
            distance_left_to_turn=0.2,
            knob_is_right=False,
            number_of_steps_taken=2,
            failure="MotionMadeNoProgress",
            failure_message="JointPositionList#2 stopped approaching a goal",
        ),
        succeeded=False,
    )

    store.add(trial=trial)

    [kept] = store.stored_trials()
    assert kept.parameters == trial.parameters
    assert kept.steps == trial.steps
    assert kept.measurements == trial.measurements
