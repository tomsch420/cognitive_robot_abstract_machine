"""
Running one of RoboCasa's atomic tasks in a process of its own, through the script that
runs one task, and how that run ended.
"""

from __future__ import annotations

import re
import subprocess
import sys
import time
from dataclasses import dataclass
from pathlib import Path

from experiments.robocasa_atomic_tasks.command_line import (
    ResultFile,
    TaskExitStatus,
    TaskRunOption,
)
from experiments.robocasa_atomic_tasks.robots import RobotModel
from krrood.patterns.called_positionally import called_positionally

# %% how a run ended


@dataclass(kw_only=True)
class TaskOutcome:
    """
    How the run of one task ended.
    """

    task: str
    """
    The name of the task.
    """

    seed: int
    """
    The seed RoboCasa sampled the task's scene with.
    """

    succeeded: bool
    """
    Whether RoboCasa's own check found the task accomplished.
    """

    seconds: float
    """
    How long the run took.
    """

    exit_status: int
    """
    The exit status of the task's process, see
    :class:`~experiments.robocasa_atomic_tasks.command_line.TaskExitStatus`; negative if
    a signal ended it, such as the alarm of its time limit.
    """

    log: Path
    """
    The file the task's process wrote its output to.
    """

    def failure_line(self) -> str | None:
        """
        :return: The last line of :attr:`log` that names an exception and its message,
            shortened to 200 characters; ``None`` if the run succeeded or no line names
            one.
        """
        if self.succeeded:
            return None
        exception_lines = [
            line
            for line in self.log.read_text(errors="replace").splitlines()
            if re.match(r"^[A-Za-z_][\w.]*(Error|Exception|Failure|[A-Z]\w+): ", line)
            and not line.startswith(("WARNING", "INFO", "DEBUG"))
        ]
        return exception_lines[-1][:200] if exception_lines else None


# %% running a task


@dataclass(kw_only=True)
class TaskRun:
    """
    How tasks are run, each in a process of its own.
    """

    task_script: Path
    """
    The script that runs one task.
    """

    results: Path
    """
    The directory the tasks' logs and videos are written to.
    """

    seed: int
    """
    The seed RoboCasa samples the tasks' scenes with.
    """

    time_limit: int
    """
    How many seconds a task may run.
    """

    video: bool
    """
    Whether every task records a video of itself.
    """

    physics: bool
    """
    Whether the tasks are simulated physically in MuJoCo.
    """

    robot: RobotModel
    """
    The robot that performs the tasks.
    """

    @called_positionally
    def run(self, task: str) -> TaskOutcome:
        """
        :param task: The name of a task.
        :return: How its run, in a process of its own, ended.
        """
        start = time.time()
        command = [
            sys.executable,
            str(self.task_script),
            task,
            TaskRunOption.SEED,
            str(self.seed),
            TaskRunOption.TIME_LIMIT,
            str(self.time_limit),
            TaskRunOption.ROBOT,
            self.robot,
        ]
        if self.video:
            command += [
                TaskRunOption.VIDEO,
                str(self.results / ResultFile.VIDEO.for_task(task)),
            ]
        if self.physics:
            command.append(TaskRunOption.PHYSICS)
        log_path = self.results / ResultFile.LOG.for_task(task)
        with log_path.open("w") as log:
            process = subprocess.run(command, stdout=log, stderr=subprocess.STDOUT)
        return TaskOutcome(
            task=task,
            seed=self.seed,
            succeeded=process.returncode == TaskExitStatus.ACCOMPLISHED,
            seconds=round(time.time() - start),
            exit_status=process.returncode,
            log=log_path,
        )
