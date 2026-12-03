"""
Rerun the atomic tasks' test suite and every task with the PandaOmron in physics, and
write what the RoboCasa goal board takes from it.

Run with::

    python experiments/scripts/robocasa_atomic_tasks/check_task_board.py --results ~/board_check
    python experiments/scripts/robocasa_atomic_tasks/check_task_board.py --tasks OpenOven PreheatOven --no-tests

The results directory gets the logs of every run, the test suite's JUnit report and
``board_update.json``: the fields of the board's ``board/state`` document to merge, and
its ``board/checks`` document.
"""

from __future__ import annotations

import argparse
import json
import os
import shutil
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from datetime import date
from pathlib import Path

from experiments.robocasa_atomic_tasks.catalogue import TaskModule
from experiments.robocasa_atomic_tasks.robots import RobotModel
from experiments.robocasa_atomic_tasks.task_board import (
    BoardCheck,
    CheckedRevision,
    PytestRunOutcome,
    TaskCheck,
)
from experiments.robocasa_atomic_tasks.task_processes import TaskOutcome, TaskRun

# %% the command line

repository = Path(__file__).resolve().parents[3]
tasks = TaskModule.tasks_by_name
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--results", type=Path, default=Path("board_check"))
parser.add_argument("--tasks", nargs="*", choices=sorted(tasks), default=None)
parser.add_argument("--seeds", nargs="+", type=int, default=[0, 1, 2, 3, 4])
parser.add_argument("--workers", type=int, default=32)
parser.add_argument("--time-limit", type=int, default=1800)
parser.add_argument("--environment", default="panda-physics")
parser.add_argument("--no-tests", action="store_true")
arguments = parser.parse_args()
arguments.results.mkdir(parents=True, exist_ok=True)

# each of the many processes keeps its numeric libraries to a few threads
quiet_threads = {
    name: "4"
    for name in (
        "OMP_NUM_THREADS",
        "OPENBLAS_NUM_THREADS",
        "MKL_NUM_THREADS",
        "NUMBA_NUM_THREADS",
    )
}
os.environ.update(quiet_threads)
revision = CheckedRevision(
    commit=subprocess.run(
        ["git", "rev-parse", "--short=10", "HEAD"],
        cwd=repository,
        capture_output=True,
        text=True,
        check=True,
    ).stdout.strip(),
    date=date.today().isoformat(),
)

# %% the test suite

test_suite = None
if not arguments.no_tests:
    report = arguments.results / "tests.xml"
    display = ["xvfb-run", "-a"] if shutil.which("xvfb-run") else []
    subprocess.run(
        display
        + [
            sys.executable,
            "-m",
            "pytest",
            "-q",
            "-n",
            str(arguments.workers),
            "--dist",
            "load",
            f"--junitxml={report}",
            "test/experiments_test/robocasa_atomic_tasks_test",
        ],
        cwd=repository,
        env={**os.environ, "CRAM_ORM_BUILD": "never"},
    )
    test_suite = PytestRunOutcome.from_junit_xml(report)

# %% every task with every seed

task_runs = {}
for seed in arguments.seeds:
    seed_results = arguments.results / f"seed_{seed}"
    seed_results.mkdir(exist_ok=True)
    task_runs[seed] = TaskRun(
        task_script=Path(__file__).with_name("run_task.py"),
        results=seed_results,
        seed=seed,
        time_limit=arguments.time_limit,
        video=False,
        physics=True,
        robot=RobotModel.PANDA_OMRON,
    )
names = arguments.tasks or sorted(tasks)
runs = [(seed, name) for name in names for seed in arguments.seeds]


def run_one(seed_and_task: tuple[int, str]) -> TaskOutcome:
    """
    :param seed_and_task: The seed and the name of the task.
    :return: How the task's run with that seed ended.
    """
    seed, name = seed_and_task
    return task_runs[seed].run(name)


with ThreadPoolExecutor(arguments.workers) as pool:
    outcomes = list(pool.map(run_one, runs))

# %% what the board takes

check = BoardCheck(
    environment=arguments.environment,
    revision=revision,
    task_checks=[
        TaskCheck(
            task=name,
            outcomes=[outcome for outcome in outcomes if outcome.task == name],
        )
        for name in names
    ],
    test_suite=test_suite,
)
(arguments.results / "board_update.json").write_text(
    json.dumps(
        {
            "board/state": check.board_state_update(),
            "board/checks": check.board_checks_document(),
        },
        indent=2,
    )
)
for task_check in check.task_checks:
    print(f"{task_check.task:32} {task_check.status}")
checks = check.board_checks_document()
print(
    f"{checks['solved']} solved, {checks['partly']} partly of {checks['tasks']} at "
    f"{revision.commit}"
)
if test_suite is not None:
    print(f"tests: {test_suite.passed} passed, {len(test_suite.failed)} failed")
