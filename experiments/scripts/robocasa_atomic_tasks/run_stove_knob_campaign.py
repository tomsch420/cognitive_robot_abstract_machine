"""
Try the steps of turning the knob of one of RoboCasa's stove tasks with the PandaOmron,
in worker processes, and keep every trial in a database.

The first round changes the steps the task's solution takes; a round given the databases
of earlier rounds draws the steps and their parameters from the trials that succeeded.
"""

from __future__ import annotations

import argparse
import logging
from pathlib import Path

from experiments.robocasa_atomic_tasks.robots import RobotModel
from experiments.robocasa_atomic_tasks.stove import LowerHeat, TurnOffStove, TurnOnStove
from experiments.robocasa_atomic_tasks.stove_knob_trials import (
    ChangedScripts,
    KnobSetup,
    KnobStructureSpace,
    KnobTrialModel,
    KnobTrialsInADatabase,
)
from krrood.parametrization.trials.campaigns import TrialCampaign
from krrood.parametrization.trials.parameter_spaces import GivenParameters
from krrood.parametrization.trials.structure_campaigns import StructureThenParameters
from krrood_compute_resources.workers import WorkerPool

# %% running the campaign


def main() -> None:
    """
    Run one round of the campaign as the command line asks.
    """
    tasks = {task.__name__: task for task in (TurnOffStove, TurnOnStove, LowerHeat)}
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
    parser.add_argument("--trials", type=int, default=40)
    parser.add_argument("--workers", type=int, default=2)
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
        for trial in KnobTrialsInADatabase(
            database_url=f"sqlite:///{database}"
        ).stored_trials()
    ]
    if earlier_trials:
        # every sequence of steps is listed to explore, which is out of reach here
        parameter_source = StructureThenParameters(
            structure_space=KnobStructureSpace(),
            trial_model=KnobTrialModel(trials=earlier_trials),
            number_of_draws=arguments.trials,
            exploration_share=0.0,
            draw_seed=arguments.draw_seed,
        )
    else:
        parameter_source = ChangedScripts(
            number_of_draws=arguments.trials, draw_seed=arguments.draw_seed
        )
    campaign = TrialCampaign(
        setup=KnobSetup(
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
