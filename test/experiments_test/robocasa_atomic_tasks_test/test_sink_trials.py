"""
Tests of the trials of RoboCasa's sink tasks: which action each campaign varies and how
a trial performs the task with its parameters.
"""

from __future__ import annotations

import pytest

pytest.importorskip("robosuite", reason="robosuite is not installed")

from experiments.robocasa_atomic_tasks.sink import (
    AdjustWaterTemperature,
    TurnOnSinkFaucet,
)
from experiments.robocasa_atomic_tasks.sink_trials import (
    SinkCampaign,
    SinkTaskSetup,
    TurnOnTheFaucetParameters,
    TurnOnTheFaucetSpace,
    TurnTheWaterColdSpace,
    TurnTheWaterHotSpace,
)

# %% the campaigns


@pytest.mark.parametrize(
    ("campaign", "space_type", "task_type"),
    [
        (SinkCampaign.TURNING_ON_THE_FAUCET, TurnOnTheFaucetSpace, TurnOnSinkFaucet),
        (
            SinkCampaign.TURNING_THE_WATER_HOT,
            TurnTheWaterHotSpace,
            AdjustWaterTemperature,
        ),
        (
            SinkCampaign.TURNING_THE_WATER_COLD,
            TurnTheWaterColdSpace,
            AdjustWaterTemperature,
        ),
    ],
)
def test_a_campaign_varies_its_action_in_its_task(
    campaign: SinkCampaign, space_type: type, task_type: type
):
    task = campaign.create_task(seed=3)

    assert isinstance(campaign.create_space(), space_type)
    assert type(task) is task_type
    assert task.seed == 3


# %% performing a trial


def test_a_trial_turns_the_faucet_on_with_its_parameters(tmp_path):
    setup = SinkTaskSetup(
        database_url=f"sqlite:///{tmp_path / 'trials.sqlite'}",
        task=SinkCampaign.TURNING_ON_THE_FAUCET.create_task(seed=0),
    )
    parameters = TurnOnTheFaucetParameters(
        stand_distance=0.815,
        stand_sideways_offset=0.0,
        approach_distance=0.13,
        contact_height_share=0.79,
        finger_gap=0.01,
    )

    with setup.performing() as performer:
        trial = performer.perform(parameters=parameters)

    assert trial.succeeded
    assert trial.measurements.failure is None
    assert trial.parameters is parameters
