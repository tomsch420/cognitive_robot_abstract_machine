"""
Try ways of standing and holding the hand to press the button of one of RoboCasa's tasks
with the PandaOmron, in worker processes, and keep every trial in a database.

The first round draws uniformly; a round given the databases of earlier rounds draws
near the trials that succeeded.
"""

from __future__ import annotations

import argparse
import logging
from pathlib import Path

from experiments.robocasa_atomic_tasks.blender import TurnOnBlender
from experiments.robocasa_atomic_tasks.button_trials import (
    ButtonSetup,
    ButtonTrialModel,
    ButtonTrialsInADatabase,
    PressParameterSpace,
)
from experiments.robocasa_atomic_tasks.coffee import StartCoffeeMachine
from experiments.robocasa_atomic_tasks.microwave import (
    TurnOffMicrowave,
    TurnOnMicrowave,
)
from experiments.robocasa_atomic_tasks.robots import RobotModel
from krrood.parametrization.model_registries import UniformPriorRegistry
from krrood.parametrization.trials.campaigns import TrialCampaign
from krrood.parametrization.trials.parameter_spaces import (
    DrawnParameters,
    GivenParameters,
)
from krrood_compute_resources.workers import WorkerPool

# %% running the campaign


def main() -> None:
    """
    Run one round of the campaign as the command line asks.
    """
    tasks = {
        task.__name__: task
        for task in (
            TurnOnMicrowave,
            TurnOffMicrowave,
            StartCoffeeMachine,
            TurnOnBlender,
        )
    }
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("task", choices=list(tasks))
    parser.add_argument("--seed", type=int, default=0, help="RoboCasa's seed")
    parser.add_argument("--database", type=Path, required=True, help="SQLite file")
    parser.add_argument(
        "--learn-from",
        type=Path,
        nargs="*",
        default=[],
        help="databases of the earlier rounds",
    )
    parser.add_argument("--trials", type=int, default=100)
    parser.add_argument("--workers", type=int, default=1)
    parser.add_argument("--gigabytes-per-worker", type=float, default=6.0)
    parser.add_argument("--draw-seed", type=int, default=0)
    arguments = parser.parse_args()
    logging.basicConfig(
        level=logging.INFO, format="%(asctime)s %(process)d %(name)s: %(message)s"
    )
    arguments.database.parent.mkdir(parents=True, exist_ok=True)
    earlier_trials = [
        trial
        for database in arguments.learn_from
        for trial in ButtonTrialsInADatabase(
            database_url=f"sqlite:///{database}"
        ).stored_trials()
    ]
    parameter_source = DrawnParameters(
        parameter_space=PressParameterSpace(),
        model_registry=(
            ButtonTrialModel(trials=earlier_trials).registry_near_successes()
            if earlier_trials
            else UniformPriorRegistry()
        ),
        number_of_draws=arguments.trials,
        draw_seed=arguments.draw_seed,
    )
    campaign = TrialCampaign(
        setup=ButtonSetup(
            database_url=f"sqlite:///{arguments.database}",
            task=tasks[arguments.task](
                robot=RobotModel.PANDA_OMRON, physics=True, seed=arguments.seed
            ),
        ),
        # the workers get the campaign, which a fitted model cannot be sent along with
        parameter_source=GivenParameters(
            parameters=parameter_source.parameters_to_try()
        ),
        worker_pool=WorkerPool(
            number_of_workers=arguments.workers,
            memory_per_worker=int(arguments.gigabytes_per_worker * 1024**3),
        ),
    )
    kept = campaign.run()
    logging.info("Kept %d trials in %s", kept, arguments.database)


if __name__ == "__main__":
    main()
