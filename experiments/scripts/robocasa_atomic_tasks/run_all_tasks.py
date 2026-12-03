"""
Run every one of RoboCasa's atomic tasks, each in a process of its own running
``run_task.py``, and report which the robot accomplished.

Run with::

    python experiments/scripts/robocasa_atomic_tasks/run_all_tasks.py --workers 8 --results ~/atomic_tasks
    python experiments/scripts/robocasa_atomic_tasks/run_all_tasks.py --tasks OpenDrawer TurnOnStove
    python experiments/scripts/robocasa_atomic_tasks/run_all_tasks.py --videos --physics
    python experiments/scripts/robocasa_atomic_tasks/run_all_tasks.py --physics --robot panda_omron

Every task writes its log, and with ``--videos`` a video seen from the robot's
camera, into the results directory; the outcomes are collected there too.
"""

from __future__ import annotations

import argparse
import json
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from experiments.robocasa_atomic_tasks.catalogue import TaskModule
from experiments.robocasa_atomic_tasks.command_line import ResultFile
from experiments.robocasa_atomic_tasks.robots import RobotModel
from experiments.robocasa_atomic_tasks.task_processes import TaskRun
from krrood.adapters.json_serializer import DataclassJSONSerializer

# %% the command line

tasks = TaskModule.tasks_by_name
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--tasks", nargs="*", choices=sorted(tasks), default=None)
parser.add_argument("--results", type=Path, default=Path("atomic_task_results"))
parser.add_argument("--workers", type=int, default=4)
parser.add_argument("--seed", type=int, default=0)
parser.add_argument("--time-limit", type=int, default=1800)
parser.add_argument("--videos", action="store_true")
parser.add_argument("--physics", action="store_true")
parser.add_argument(
    "--robot", type=RobotModel, choices=list(RobotModel), default=RobotModel.PR2
)
arguments = parser.parse_args()

# %% running every task

arguments.results.mkdir(parents=True, exist_ok=True)
task_run = TaskRun(
    task_script=Path(__file__).with_name("run_task.py"),
    results=arguments.results,
    seed=arguments.seed,
    time_limit=arguments.time_limit,
    video=arguments.videos,
    physics=arguments.physics,
    robot=arguments.robot,
)
with ThreadPoolExecutor(arguments.workers) as pool:
    outcomes = list(pool.map(task_run.run, arguments.tasks or sorted(tasks)))
(arguments.results / ResultFile.OUTCOMES).write_text(
    json.dumps(
        [DataclassJSONSerializer.to_json(instance=outcome) for outcome in outcomes],
        indent=2,
    )
)
for outcome in outcomes:
    print(
        f"{outcome.task:32} {'succeeded' if outcome.succeeded else 'failed':10}"
        f" {outcome.seconds:6.0f} s"
    )
print(
    f"{sum(outcome.succeeded for outcome in outcomes)} of {len(outcomes)} accomplished"
)
