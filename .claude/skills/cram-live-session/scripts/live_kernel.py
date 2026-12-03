#!/usr/bin/env python3
"""
Drive the live session kernel in a container on a remote server from this machine::

    live_kernel.py start [--task NAME]       start the kernel, set the session up, connect the viewer
    live_kernel.py setup [--task NAME]       set the session up again in a running kernel
    live_kernel.py view                      relay the viewer and the live view, check both
    live_kernel.py perform FILE [--cells A:B] perform FILE's cells through the session
    live_kernel.py raw FILE                  run FILE as it is, outside the session
    live_kernel.py wait NAME                 keep following the output of an earlier run
    live_kernel.py status                    whether the kernel computes or sleeps
    live_kernel.py interrupt                 raise KeyboardInterrupt in the kernel

Commands run detached inside the container and write their output to the exchange
directory, because an attached ``docker exec`` can hang on exit; that output streams
back as it is written. Every call to the server shares one ssh connection. Every option
defaults to the ``LIVE_*`` environment variable of the same name.
"""

from __future__ import annotations

import argparse
import logging
import os
import selectors
import shlex
import socket
import subprocess
import sys
import tempfile
import time
import urllib.parse
import urllib.request
from dataclasses import dataclass, field
from datetime import timedelta
from enum import IntEnum, StrEnum
from pathlib import Path, PurePosixPath

from typing_extensions import BinaryIO

logger = logging.getLogger(__name__)

# %% names


class SkillPath(StrEnum):
    """
    The files of this skill, relative to the repository root.
    """

    PERFORM_CELLS = ".claude/skills/cram-live-session/scripts/perform_cells.py"
    """
    The script sending a cell script to the kernel, run inside the container.
    """

    START_SESSION = ".claude/skills/cram-live-session/scripts/start_session.sh"
    """
    The script starting the kernel, run inside the container.
    """

    SESSION_TEMPLATE = ".claude/skills/cram-live-session/templates/robocasa_session.py"
    """
    The cell script that sets a session up.
    """


class SessionFile(StrEnum):
    """
    The files of a session, in its session directory.
    """

    KERNEL_CONNECTION = "kernel.json"
    """
    The connection file the kernel is started with.
    """

    SESSION_SETTINGS = "session_settings.py"
    """
    The cell script defining the settings the template reads.
    """

    VIEWER_LOG = "viewer.log"
    """
    What the viewer started by :class:`LiveView` prints.
    """


class Command(StrEnum):
    """
    The commands of this script.
    """

    START = "start"
    """
    Start the kernel, set the session up and connect the viewer.
    """

    SETUP = "setup"
    """
    Set the session up again in a running kernel.
    """

    VIEW = "view"
    """
    Relay the viewer and the live view to this machine and check that the viewer
    answers.
    """

    PERFORM = "perform"
    """
    Perform a cell script's cells through the session.
    """

    RAW = "raw"
    """
    Run a script as it is, outside the session.
    """

    WAIT = "wait"
    """
    Keep following the output of an earlier run.
    """

    STATUS = "status"
    """
    Tell whether the kernel computes or sleeps.
    """

    INTERRUPT = "interrupt"
    """
    Raise :class:`KeyboardInterrupt` in the kernel.
    """


class LogMarker(StrEnum):
    """
    The text that marks a line of a run's output.
    """

    EXIT = "EXIT "
    """
    Begins the last line of a run, followed by its exit status.
    """


class RunEndExitStatus(IntEnum):
    """
    How following a run ended, as the exit status of this script; a run that finished
    ends it with its own exit status instead.
    """

    DEADLOCKED = 2
    """
    The kernel slept without output, most likely in a deadlock.
    """

    STILL_RUNNING = 3
    """
    The run had not finished when the wait was over.
    """

    KERNEL_GONE = 4
    """
    The kernel stopped running during the run.
    """

    CONNECTION_LOST = 5
    """
    The connection streaming the run's output closed before the run ended.
    """


class SecureShellOption(StrEnum):
    """
    The ssh client options this script sets.
    """

    CONTROL_MASTER = "ControlMaster"
    """
    Whether a call opens a connection later calls share.
    """

    CONTROL_PATH = "ControlPath"
    """
    The socket of the shared connection.
    """

    CONTROL_PERSIST = "ControlPersist"
    """
    How long the shared connection stays open after its last call.
    """


# %% the remote container


@dataclass(kw_only=True)
class RemoteContainer:
    """
    A docker container on a server reachable by ssh.
    """

    server: str
    """
    The ssh destination of the server.
    """

    container: str
    """
    The name of the container.
    """

    shared_connection_socket: Path = field(
        default_factory=lambda: Path.home() / ".ssh" / "live-kernel-%C"
    )
    """
    The socket of the ssh connection every call shares; ``%C`` stands for a hash of the
    destination. Its path must stay shorter than a Unix socket's limit of 107 bytes.
    """

    shared_connection_lifetime: timedelta = timedelta(minutes=10)
    """
    How long the shared connection stays open after its last call.
    """

    @property
    def secure_shell_command(self) -> list[str]:
        """
        The call of the ssh program to the server, sharing its connection, before the
        remote command.
        """
        options = {
            SecureShellOption.CONTROL_MASTER: "auto",
            SecureShellOption.CONTROL_PATH: self.shared_connection_socket,
            SecureShellOption.CONTROL_PERSIST: int(
                self.shared_connection_lifetime.total_seconds()
            ),
        }
        arguments = ["ssh"]
        for option, value in options.items():
            arguments += ["-o", f"{option}={value}"]
        return [*arguments, self.server]

    def run_on_server(self, *, command: str, standard_input: str = "") -> str:
        """
        :param command: A shell command for the server.
        :param standard_input: What the command reads from its standard input.
        :return: What the command printed.
        """
        return subprocess.run(
            [*self.secure_shell_command, command],
            input=standard_input,
            capture_output=True,
            text=True,
        ).stdout

    def start_on_server(self, *, command: str) -> subprocess.Popen[bytes]:
        """
        :param command: A shell command for the server.
        :return: The running command, its output unbuffered, to read as it is printed.
        """
        return subprocess.Popen(
            [*self.secure_shell_command, command],
            stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE,
            bufsize=0,
        )

    def detached_container_command(self, *, command: str) -> str:
        """
        :param command: A shell command for inside the container.
        :return: The server's shell command starting it inside the container without
            waiting for it.
        """
        return f"docker exec -d {self.container} bash -c {shlex.quote(command)}"

    def process_id_on_server(self, *, command_line_part: str) -> int | None:
        """
        :param command_line_part: Text the process's command line contains.
        :return: The server's id of the first such process in the container; none if no
            process matches.
        """
        for line in self.run_on_server(
            command=f"docker top {self.container} -o pid,args"
        ).splitlines()[1:]:
            process_id, arguments = line.strip().split(maxsplit=1)
            if command_line_part in arguments and "bash -c" not in arguments:
                return int(process_id)
        return None

    def listening_ports(self) -> set[int]:
        """
        :return: The TCP ports something in the container listens on.
        """
        listening_state = "0A"
        sockets = self.run_on_server(
            command=f"docker exec {self.container} cat /proc/net/tcp /proc/net/tcp6"
        ).splitlines()
        return {
            int(fields[1].rsplit(":", 1)[1], 16)
            for fields in (line.split() for line in sockets)
            if len(fields) > 3 and fields[3] == listening_state
        }

    @property
    def network_address(self) -> str:
        """
        The container's address on the server's docker network.
        """
        return self.run_on_server(
            command="docker inspect -f '{{.NetworkSettings.IPAddress}}' "
            f"{self.container}"
        ).strip()

    def cpu_ticks(self, *, process_id: int, duration: timedelta) -> int:
        """
        :param process_id: The server's id of a process.
        :param duration: How long to count.
        :return: The CPU ticks the process used in that time.
        """
        read_ticks = f"awk '{{print $14+$15}}' /proc/{process_id}/stat"
        return int(
            self.run_on_server(
                command=f"a=$({read_ticks}); sleep {duration.total_seconds()}; "
                f"b=$({read_ticks}); echo $((b-a))"
            )
        )


# %% the session's settings


@dataclass(kw_only=True)
class SessionSettings:
    """
    What the template sets a session up with.
    """

    task: str
    """
    The name of the RoboCasa task the PandaOmron performs.
    """

    seed: int
    """
    The seed RoboCasa samples the task's scene with.
    """

    live_port: int
    """
    The port inside the container the live view is published on.
    """

    def to_cell_script(self) -> str:
        """
        :return: A script defining the settings under the names the template reads.
        """
        return (
            f"task_name = {self.task!r}\n"
            f"seed = {self.seed!r}\n"
            f"live_port = {self.live_port!r}\n"
        )


# %% the kernel


@dataclass(kw_only=True)
class LiveKernel:
    """
    The live session kernel in a remote container, and the directory both sides share.
    """

    container: RemoteContainer
    """
    The container the kernel runs in.
    """

    exchange_on_server: PurePosixPath
    """
    The server's side of a directory mounted into the container.
    """

    exchange_in_container: PurePosixPath
    """
    The container's side of that directory.
    """

    repository_in_container: PurePosixPath
    """
    The repository inside the container.
    """

    environment_script: PurePosixPath
    """
    The script inside the container that puts CRAM and ROS on the paths.
    """

    session_directory: PurePosixPath
    """
    The directory inside the container holding the kernel's connection file and log.
    """

    wait: timedelta
    """
    How long to follow a run before leaving it running.
    """

    silence: timedelta
    """
    How long the kernel may sleep without output before it counts as deadlocked.
    """

    busy_check_period: timedelta = timedelta(seconds=5)
    """
    How long the kernel's CPU use is counted to tell whether it computes or sleeps.
    """

    busy_cpu_ticks: int = 20
    """
    The fewest CPU ticks in a :attr:`busy_check_period` of a kernel that computes rather
    than sleeps.
    """

    @property
    def connection_file(self) -> PurePosixPath:
        """
        The kernel's connection file inside the container.
        """
        return self.session_directory / SessionFile.KERNEL_CONNECTION

    @property
    def process_id(self) -> int | None:
        """
        The server's id of the kernel's process; none if it does not run.
        """
        return self.container.process_id_on_server(
            command_line_part=f"-m ipykernel_launcher -f {self.connection_file}"
        )

    def start(self, *, template: Path, settings: SessionSettings) -> int:
        """
        Start the kernel, wait for it, and set the session up.

        :param template: The cell script setting the session up, run raw.
        :param settings: What the template sets the session up with.
        :return: The setup run's exit status, or how following it ended.
        """
        if self.process_id is not None:
            logger.info("The kernel runs already; 'setup' sets the session up again.")
            return 0
        kernel_environment = {
            "LIVE_REPOSITORY": self.repository_in_container,
            "LIVE_ENVIRONMENT_SCRIPT": self.environment_script,
            "LIVE_SESSION_DIRECTORY": self.session_directory,
        }
        assignments = " ".join(
            f"{name}={value}" for name, value in kernel_environment.items()
        )
        self.container.run_on_server(
            command=self.container.detached_container_command(
                command=f"{assignments} bash "
                f"{self.repository_in_container / SkillPath.START_SESSION}"
            )
        )
        kernel_start = self.run_detached(
            name="kernel_start",
            command=f"until [ -f {self.connection_file} ]; do sleep 1; done",
        )
        if kernel_start != 0:
            return kernel_start
        return self.set_up(template=template, settings=settings)

    def set_up(self, *, template: Path, settings: SessionSettings) -> int:
        """
        Define the settings in the kernel, then run the template there.

        :param template: The cell script setting the session up, run raw.
        :param settings: What the template sets the session up with.
        :return: The first failed run's exit status, or how following it ended.
        """
        with tempfile.TemporaryDirectory() as directory:
            settings_script = Path(directory) / SessionFile.SESSION_SETTINGS
            settings_script.write_text(settings.to_cell_script())
            defined = self.send_script(
                script=settings_script, perform_arguments=["--raw"]
            )
        if defined != 0:
            return defined
        return self.send_script(script=template, perform_arguments=["--raw"])

    def send_script(self, *, script: Path, perform_arguments: list[str]) -> int:
        """
        Copy a cell script to the exchange directory and send it to the kernel.

        :param script: The cell script on this machine.
        :param perform_arguments: The arguments of the perform script after the file.
        :return: The run's exit status, or how following it ended.
        """
        name = script.stem
        arguments = [
            str(self.exchange_in_container / f"{name}.py"),
            *perform_arguments,
            "--connection-file",
            str(self.connection_file),
        ]
        return self.run_detached(
            name=name,
            command=f"cd {self.repository_in_container} && "
            f"source {self.environment_script} && python -u "
            f"{self.repository_in_container / SkillPath.PERFORM_CELLS} "
            f"{shlex.join(arguments)}",
            script=script,
        )

    def run_detached(
        self, *, name: str, command: str, script: Path | None = None
    ) -> int:
        """
        Run a command in the container, its output going to the exchange directory, and
        follow that output.

        :param name: The name of the run, which names its output file and its script.
        :param command: The command.
        :param script: A file on this machine copied to the exchange directory before
            the command starts.
        :return: The run's exit status, or how following it ended.
        """
        output = self.exchange_in_container / f"{name}.log"
        steps = [f"rm -f {self.exchange_on_server / f'{name}.log'}"]
        if script is not None:
            steps.append(f"cat > {self.exchange_on_server / f'{name}.py'}")
        steps.append(
            self.container.detached_container_command(
                command=f"({command}) > {output} 2>&1; "
                f"echo {LogMarker.EXIT}$? >> {output}"
            )
        )
        self.container.run_on_server(
            command=" && ".join(steps),
            standard_input="" if script is None else script.read_text(),
        )
        return self.follow(name=name)

    def follow(self, *, name: str) -> int:
        """
        Log a run's output as it is written, until the run ends, :attr:`wait` passes, or
        the kernel sleeps through :attr:`silence` without output.

        :param name: The name of the run.
        :return: The run's exit status, or how following it ended.
        """
        tail = self.container.start_on_server(
            command=f"tail -n +1 -F {self.exchange_on_server / f'{name}.log'} "
            "2>/dev/null"
        )
        exit_status = RunOutputFollower(
            kernel=self, output=tail.stdout, name=name
        ).follow()
        tail.terminate()
        return exit_status

    def is_sleeping(self, *, process_id: int) -> bool:
        """
        :param process_id: The server's id of the kernel's process.
        :return: Whether the kernel used fewer than :attr:`busy_cpu_ticks` in a
            :attr:`busy_check_period`.
        """
        return (
            self.container.cpu_ticks(
                process_id=process_id, duration=self.busy_check_period
            )
            < self.busy_cpu_ticks
        )

    def interrupt(self) -> None:
        """
        Raise :class:`KeyboardInterrupt` in the kernel.
        """
        self.container.run_on_server(
            command=self.container.detached_container_command(
                command=f"kill -INT $(pgrep -f '^[^ ]*python[^ ]* -m ipykernel_launcher "
                f"-f {self.connection_file}')"
            )
        )


# %% the viewer


@dataclass(kw_only=True)
class LiveView:
    """
    The cramera viewer and the live view of a session, relayed from the container to the
    same ports on this machine.
    """

    kernel: LiveKernel
    """
    The kernel whose session publishes the live view.
    """

    viewer_port: int
    """
    The port of the viewer, inside the container and on this machine.
    """

    live_port: int
    """
    The port the session publishes its live view on, inside the container and on this
    machine.
    """

    relay_port_offset: int = 10000
    """
    How far above a port the container's relay to it listens on its network address.
    """

    answer_timeout: timedelta = timedelta(seconds=60)
    """
    How long the viewer may take to answer on this machine.
    """

    @property
    def viewer_address(self) -> str:
        """
        The address that opens the viewer on this machine, connected to the live view.
        """
        live = urllib.parse.quote(f"http://127.0.0.1:{self.live_port}", safe="")
        return f"http://127.0.0.1:{self.viewer_port}/?live={live}"

    def connect(self) -> int:
        """
        Start whatever of the viewer, the relays and the forwards to this machine is
        missing, and tell the developer where to open the viewer.

        :return: 0 if the viewer answers on this machine, 1 otherwise.
        """
        container = self.kernel.container
        network_address = container.network_address
        listening = container.listening_ports()
        if self.viewer_port not in listening:
            self.start_viewer()
        ports = [self.viewer_port, self.live_port]
        for port in ports:
            if port + self.relay_port_offset not in listening:
                self.relay_in_the_container(port=port, network_address=network_address)
        missing = [port for port in ports if not self.listens_here(port=port)]
        if missing:
            self.forward_to_this_machine(ports=missing, network_address=network_address)
        if not self.viewer_answers():
            logger.warning(
                "The viewer does not answer on port %s; its output is in %s.",
                self.viewer_port,
                self.kernel.session_directory / SessionFile.VIEWER_LOG,
            )
            return 1
        logger.info("Viewer: %s", self.viewer_address)
        if self.live_port not in container.listening_ports():
            logger.info(
                "The live view starts publishing with the session's first plan."
            )
        return 0

    def start_viewer(self) -> None:
        """
        Start the viewer in the container, in the kernel's environment.
        """
        viewer = (
            f"import sys; sys.argv = ['cramera', '--port', '{self.viewer_port}']; "
            "from cramera.command_line import main; main()"
        )
        container = self.kernel.container
        container.run_on_server(
            command=container.detached_container_command(
                command=f"source {self.kernel.environment_script} && "
                f"python3 -c {shlex.quote(viewer)} > "
                f"{self.kernel.session_directory / SessionFile.VIEWER_LOG} 2>&1"
            )
        )
        logger.info("Started the viewer on port %s.", self.viewer_port)

    def relay_in_the_container(self, *, port: int, network_address: str) -> None:
        """
        Relay a port of the container's loopback to its network address.

        :param port: The port.
        :param network_address: The container's network address.
        """
        container = self.kernel.container
        container.run_on_server(
            command=container.detached_container_command(
                command=f"socat TCP-LISTEN:{port + self.relay_port_offset},"
                f"bind={network_address},fork,reuseaddr TCP:127.0.0.1:{port}"
            )
        )

    @staticmethod
    def listens_here(*, port: int) -> bool:
        """
        :param port: A port on this machine.
        :return: Whether something accepts connections on it.
        """
        with socket.socket() as probe:
            return probe.connect_ex(("127.0.0.1", port)) == 0

    def forward_to_this_machine(
        self, *, ports: list[int], network_address: str
    ) -> None:
        """
        Forward ports of this machine to the container's relays, in an ssh process of
        its own that outlives this script.

        :param ports: The ports.
        :param network_address: The container's network address.
        """
        forwards = []
        for port in ports:
            forwards += [
                "-L",
                f"127.0.0.1:{port}:{network_address}:{port + self.relay_port_offset}",
            ]
        subprocess.Popen(
            [
                "ssh",
                "-N",
                "-o",
                f"{SecureShellOption.CONTROL_PATH}=none",
                *forwards,
                self.kernel.container.server,
            ],
            stdin=subprocess.DEVNULL,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            start_new_session=True,
        )
        logger.info("Forwarding ports %s of this machine to the container.", ports)

    def viewer_answers(self) -> bool:
        """
        :return: Whether the viewer answers on this machine within
            :attr:`answer_timeout`.
        """
        deadline = time.monotonic() + self.answer_timeout.total_seconds()
        while time.monotonic() < deadline:
            if (
                self.listens_here(port=self.viewer_port)
                and self.viewer_port in self.kernel.container.listening_ports()
            ):
                with urllib.request.urlopen(
                    f"http://127.0.0.1:{self.viewer_port}/",
                    timeout=self.answer_timeout.total_seconds(),
                ) as answer:
                    return answer.status == 200
            time.sleep(1)
        return False


# %% following a run


@dataclass(kw_only=True)
class RunOutputFollower:
    """
    Logs a run's output as it is written, until the run ends, the kernel's
    :attr:`~LiveKernel.wait` passes, or the kernel sleeps through its
    :attr:`~LiveKernel.silence` without output.
    """

    kernel: LiveKernel
    """
    The kernel performing the run.
    """

    output: BinaryIO
    """
    The run's output as it is written, unbuffered.
    """

    name: str
    """
    The name of the run.
    """

    started: float = field(default_factory=time.monotonic)
    """
    When following began, on the :func:`time.monotonic` clock.
    """

    last_output: float = field(default_factory=time.monotonic)
    """
    When the run last printed or the kernel was last seen computing, on the
    :func:`time.monotonic` clock.
    """

    readable: selectors.DefaultSelector = field(
        default_factory=selectors.DefaultSelector
    )
    """
    Tells when :attr:`output` has a line to read.
    """

    def __post_init__(self) -> None:
        self.readable.register(self.output, selectors.EVENT_READ)

    @property
    def remaining_wait(self) -> timedelta:
        """
        How long following goes on before the run is left running.
        """
        return self.kernel.wait - timedelta(seconds=time.monotonic() - self.started)

    @property
    def silent(self) -> timedelta:
        """
        How long the run has printed nothing.
        """
        return timedelta(seconds=time.monotonic() - self.last_output)

    def follow(self) -> int:
        """
        :return: The run's exit status, or how following it ended.
        """
        while self.remaining_wait > timedelta():
            if self.line_arrives():
                exit_status = self.log_next_line()
            else:
                exit_status = self.check_silent_kernel()
            if exit_status is not None:
                return exit_status
        logger.warning(
            "Still running after %s; continue with 'wait %s'.",
            self.kernel.wait,
            self.name,
        )
        return RunEndExitStatus.STILL_RUNNING

    def line_arrives(self) -> bool:
        """
        :return: Whether a line arrives before the wait or the silence is over.
        """
        timeout = min(self.remaining_wait, self.kernel.silence - self.silent)
        return bool(self.readable.select(timeout=max(timeout.total_seconds(), 0)))

    def log_next_line(self) -> int | None:
        """
        :return: The run's exit status if the line ends the run, or
            :attr:`RunEndExitStatus.CONNECTION_LOST` if the output closed; none if the
            run goes on.
        """
        line = self.output.readline()
        if not line:
            logger.warning("The connection to the server closed.")
            return RunEndExitStatus.CONNECTION_LOST
        text = line.decode(errors="replace").rstrip("\n")
        logger.info(text)
        if text.startswith(LogMarker.EXIT):
            return int(text.removeprefix(LogMarker.EXIT))
        self.last_output = time.monotonic()
        return None

    def check_silent_kernel(self) -> int | None:
        """
        :return: How following ends if the run was silent for the kernel's
            :attr:`~LiveKernel.silence` and the kernel is gone or sleeps; none if the
            run goes on.
        """
        silent = self.silent
        if silent < self.kernel.silence:
            return None
        process_id = self.kernel.process_id
        if process_id is None:
            logger.warning("The kernel no longer runs.")
            return RunEndExitStatus.KERNEL_GONE
        if self.kernel.is_sleeping(process_id=process_id):
            logger.warning(
                "The kernel sleeps without output for %s: probably deadlocked; "
                "'interrupt' shows where.",
                silent,
            )
            return RunEndExitStatus.DEADLOCKED
        self.last_output = time.monotonic()
        return None


# %% the command line


def option_with_environment_default(
    parser: argparse.ArgumentParser, name: str, default: str | None = None, **options
) -> None:
    """
    Add an option that defaults to the ``LIVE_*`` environment variable of its name.

    :param parser: The parser.
    :param name: The option's name, without dashes.
    :param default: The value when neither the option nor the variable is given; the
        option is required when there is none.
    :param options: Further arguments of the option.
    """
    variable = f"LIVE_{name.upper().replace('-', '_')}"
    value = os.environ.get(variable, default)
    parser.add_argument(
        f"--{name}",
        default=value,
        required=value is None,
        help=f"defaults to ${variable}",
        **options,
    )


def parse_command_line() -> argparse.Namespace:
    """
    :return: The parsed command line.
    """
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    option_with_environment_default(parser, "server")
    option_with_environment_default(parser, "container")
    option_with_environment_default(parser, "exchange-on-server", type=PurePosixPath)
    option_with_environment_default(
        parser, "exchange-in-container", "/root/live_logs", type=PurePosixPath
    )
    option_with_environment_default(
        parser, "repository-in-container", "/opt/cram", type=PurePosixPath
    )
    option_with_environment_default(
        parser, "environment-script", "/entrypoint.sh", type=PurePosixPath
    )
    option_with_environment_default(
        parser, "session-directory", "/root/work/live_session", type=PurePosixPath
    )
    option_with_environment_default(parser, "wait-seconds", "540", type=float)
    option_with_environment_default(parser, "silence-seconds", "90", type=float)
    option_with_environment_default(parser, "viewer-port", "8711", type=int)
    option_with_environment_default(parser, "live-port", "8765", type=int)
    commands = parser.add_subparsers(dest="command", required=True)
    for setting_up in (
        commands.add_parser(Command.START),
        commands.add_parser(Command.SETUP),
    ):
        setting_up.add_argument(
            "--template",
            type=Path,
            default=Path(__file__).resolve().parents[4] / SkillPath.SESSION_TEMPLATE,
        )
        setting_up.add_argument("--task", default="OpenMicrowave")
        setting_up.add_argument("--seed", type=int, default=0)
    commands.add_parser(Command.VIEW)
    perform = commands.add_parser(Command.PERFORM)
    perform.add_argument("file", type=Path)
    perform.add_argument(
        "--cells", default=":", help="a slice of the cells, FIRST:LAST"
    )
    commands.add_parser(Command.RAW).add_argument("file", type=Path)
    commands.add_parser(Command.WAIT).add_argument("name")
    commands.add_parser(Command.STATUS)
    commands.add_parser(Command.INTERRUPT)
    return parser.parse_args()


def main() -> None:
    """
    Run the command the command line names.
    """
    logging.basicConfig(level=logging.INFO, format="%(message)s", stream=sys.stdout)
    arguments = parse_command_line()
    kernel = LiveKernel(
        container=RemoteContainer(
            server=arguments.server, container=arguments.container
        ),
        exchange_on_server=arguments.exchange_on_server,
        exchange_in_container=arguments.exchange_in_container,
        repository_in_container=arguments.repository_in_container,
        environment_script=arguments.environment_script,
        session_directory=arguments.session_directory,
        wait=timedelta(seconds=arguments.wait_seconds),
        silence=timedelta(seconds=arguments.silence_seconds),
    )
    view = LiveView(
        kernel=kernel,
        viewer_port=arguments.viewer_port,
        live_port=arguments.live_port,
    )
    match arguments.command:
        case Command.START | Command.SETUP:
            settings = SessionSettings(
                task=arguments.task, seed=arguments.seed, live_port=arguments.live_port
            )
            if arguments.command == Command.SETUP:
                sys.exit(kernel.set_up(template=arguments.template, settings=settings))
            started = kernel.start(template=arguments.template, settings=settings)
            sys.exit(started or view.connect())
        case Command.VIEW:
            sys.exit(view.connect())
        case Command.PERFORM:
            sys.exit(
                kernel.send_script(
                    script=arguments.file,
                    perform_arguments=["--cells", arguments.cells],
                )
            )
        case Command.RAW:
            sys.exit(
                kernel.send_script(script=arguments.file, perform_arguments=["--raw"])
            )
        case Command.WAIT:
            sys.exit(kernel.follow(name=arguments.name))
        case Command.STATUS:
            process_id = kernel.process_id
            if process_id is None:
                logger.info("The kernel does not run.")
                return
            ticks = kernel.container.cpu_ticks(
                process_id=process_id, duration=kernel.busy_check_period
            )
            logger.info(
                "Kernel process %s on the server: %s CPU ticks in %s",
                process_id,
                ticks,
                kernel.busy_check_period,
            )
        case Command.INTERRUPT:
            kernel.interrupt()
            logger.info("Interrupt sent.")


if __name__ == "__main__":
    main()
