"""
The skills of this repository, which ``krrood skills`` writes into
``.claude/skills/<name>/SKILL.md``.
"""

from __future__ import annotations

from pathlib import Path

from krrood.development_tools.agents.rule import Section
from krrood.development_tools.agents.skill import AgentTool, Skill
from krrood.patterns.classproperty import classproperty

# %% CRAM live session


class WorkingLoopRules(Section):
    """
    How each step of a live session goes.
    """

    ONE_STEP_PER_INSTRUCTION = (
        "**One step per instruction.** Do what the developer asked, then stop and "
        "wait. Never chain further robot steps on your own, even when the next one "
        'seems obvious. An instruction with several parts ("open the gripper, put a '
        'finger left of the lever, push right") is one step; perform its parts in '
        "one cell"
    )

    SHOW_THE_CODE_FIRST = (
        "**Show the code before you perform it.** Every motion cell goes into the "
        "chat as a code block first, then gets performed. Measuring code may be "
        "summarised in a sentence"
    )

    REPORT_FROM_THE_REPORTS = (
        "**Report from the reports.** Every cell ends with "
        "`session.report(label=..., outcome=...)`; quote the status and whether the "
        "task's goal is reached or still open, measure where the robot got to when "
        "the step is about reaching somewhere, and say in a sentence what that means "
        "for the instruction (reached, stopped short by how much, what failed)"
    )

    DIAGNOSE_BEFORE_RETRYING = (
        "**When a step fails, diagnose before retrying.** Measure with a raw run "
        "(what is near, which joint is at its limit, which body blocks) and offer "
        "the developer concrete options with a recommendation. Do not loop through "
        "blind retries"
    )

    UNDO_INSTEAD_OF_REBUILDING = (
        "**Undo instead of rebuilding.** To retry a step, "
        "`session.revert_last_cell()`; to show steps again, "
        "`session.replay(first_cell=i, namespace=globals())`. Name a checkpoint the "
        "developer will want to come back to with `session.take_snapshot(name=...)`"
    )

    KEEP_THE_DEVELOPERS_WORDS = (
        "**Keep the developer's words.** Cell titles say what the developer asked "
        "for, in their words; they are what the history shows"
    )


class SettingUpRules(Section):
    """
    How a live session is started.
    """

    WHERE_THE_KERNEL_RUNS = (
        "The kernel runs in a container with CRAM and MuJoCo on a server reachable by "
        "ssh. `scripts/live_kernel.py` drives it from this machine; run it with the "
        "project's Python interpreter. Every option of it defaults to the `LIVE_*` "
        "environment variable of the same name (`--server` to `LIVE_SERVER`), and "
        "the defaults fit the CRAM docker image (CRAM in `/opt/cram`, environment "
        "`/entrypoint.sh`)"
    )

    ASK_FOR_THE_SERVER = (
        "Ask the developer for `LIVE_SERVER`, `LIVE_CONTAINER` and "
        "`LIVE_EXCHANGE_ON_SERVER`, the server's side of a directory mounted into the "
        "container at `LIVE_EXCHANGE_IN_CONTAINER`"
    )

    START_THE_SESSION = (
        "`live_kernel.py start --task NAME --seed N` starts the kernel in the "
        "container, runs `templates/robocasa_session.py` in it and connects the "
        "viewer. The template composes the RoboCasa task with the PandaOmron, the only "
        "robot of live sessions, starts the physics, defines `task`, `episode`, "
        "`world`, `robot`, `arm` and `run = episode.run_steps_in_turn`, and creates "
        "`session` with the task's goal and a snapshot `composed`. Pass another "
        "template with `--template` only for a scene no RoboCasa task composes"
    )

    CONNECT_THE_VIEWER = (
        "`start` ends by connecting the cramera viewer, and `live_kernel.py view` "
        "connects it again: it starts the viewer in the container on "
        "`LIVE_VIEWER_PORT` if none runs, relays it and the live view on "
        "`LIVE_LIVE_PORT` to the same ports of this machine, checks the viewer answers "
        "and prints the address to open. The live view publishes from the session's "
        "first plan on. Give a second session its own `LIVE_SESSION_DIRECTORY` and "
        "`LIVE_LIVE_PORT`"
    )

    START_AGAIN_AFTER_A_RESTART = (
        "If the kernel runs already, `start` leaves it alone; set the session up "
        "again with `live_kernel.py setup --task NAME`. After a kernel restart "
        "everything in it is gone, snapshots included"
    )


class PerformingStepsRules(Section):
    """
    How a cell is written and performed.
    """

    WRITE_THE_CELL_TO_A_FILE = (
        "Write the cell to a file in your scratchpad, starting with "
        "`# %% cell <title>` and ending with "
        '`session.report(label="...", outcome=outcome)`'
    )

    PERFORM_IT = (
        "Perform it with `live_kernel.py perform FILE`, several cells of a file with "
        "`--cells 2:4`. The output streams back as the kernel prints it. A run still "
        "going after `LIVE_WAIT_SECONDS` keeps running; follow it with "
        "`live_kernel.py wait NAME`"
    )

    MEASURE_WITH_RAW_RUNS = (
        "Use `live_kernel.py raw FILE` for measuring and for set up code: a raw run "
        "is not kept in the history, so replays do not repeat it"
    )


class CRAMLiveSessionSkill(Skill):
    """
    Driving a simulated CRAM robot cell by cell from a persistent IPython kernel.
    """

    @classproperty
    def path(cls) -> Path:
        return Path(".claude/skills/cram-live-session/SKILL.md")

    @classproperty
    def description(cls) -> str:
        return (
            "Drive a simulated CRAM robot step by step from a persistent IPython "
            "kernel while the developer says what the next step is. Use when the "
            'developer wants to "work in the IPython workflow", "tell you each '
            'step", replay or undo a step, or debug an action (e.g. in a RoboCasa '
            "kitchen) interactively."
        )

    @classproperty
    def allowed_tools(cls) -> list[AgentTool]:
        return [AgentTool.BASH, AgentTool.READ, AgentTool.WRITE, AgentTool.EDIT]

    @classproperty
    def introduction(cls) -> str:
        return (
            "The developer says what the robot does next. You write each step as a "
            "*cell*, show its code, perform it in a kernel that stays alive between "
            "steps, and report what happened. The kernel keeps the world, the robot, "
            "the simulation and every moment before a cell, so a step can be undone, "
            "retried or replayed in seconds instead of rebuilding the scene.\n\n"
            "The data structures live in CRAM (`experiments.live_session`, and the "
            "snapshot of a stepped MuJoCo simulation in "
            "`semantic_digital_twin.adapters.multi_sim`); read them, and the "
            "actions and helpers a step needs, in the codebase. The scripts next to "
            "this file drive the kernel. Code you write in cells follows `@AGENTS.md` "
            "only loosely: cells are throwaway, but anything that proves itself "
            "moves into the codebase under the full rules."
        )

    @classproperty
    def sections(cls) -> list[type[Section]]:
        return [
            WorkingLoopRules,
            SettingUpRules,
            PerformingStepsRules,
        ]


# %% RoboCasa experiments: where things are


class RoboCasaPlacesRules(Section):
    """
    Where the RoboCasa experiments live, shared by every RoboCasa skill.
    """

    BRANCH = (
        "The RoboCasa work lives on the fork's `robocasa-experiments` branch and stays "
        "there: tasks, actions found in live sessions, campaigns, board scripts and "
        "these skills. Only a change every CRAM user needs goes to cram2 main, as a "
        "pull request of its own"
    )

    CONTAINER = (
        "Tasks, tests and kernels run in the container named by `LIVE_CONTAINER` on "
        "`LIVE_SERVER` (CRAM in `/opt/cram`, environment `/root/cram_env.sh`). The "
        "container cannot push: commit in this checkout, push to the fork, then "
        "fast forward `/opt/cram` with `git fetch origin robocasa-experiments` and "
        "`git merge --ff-only FETCH_HEAD`. Changes not yet committed reach the "
        "container as a patch applied with `git apply`"
    )

    TASKS = (
        "Every RoboCasa task is a class named after it in "
        "`experiments/src/experiments/robocasa_atomic_tasks` (the module's README "
        "lists them); `solve` says what the robot does and RoboCasa's own success "
        "check judges it. Tasks run with the PandaOmron in physics: "
        "`experiments/scripts/robocasa_atomic_tasks/run_task.py NAME --robot "
        "panda_omron --physics --seed N` exits 0 when the task is accomplished, 2 "
        "when it is not, 1 on an error"
    )

    BOARD = (
        "The RoboCasa goal board is the artifact "
        "https://claude.ai/artifact/FKV977HWy6mvecA5uaH4Cn; its database document "
        "`board/state` holds every environment and each task's result per "
        "environment, `board/checks` the last check and `board/campaigns` the "
        "campaigns. Read a document with `db_get` and write it with `db_write` "
        "(`merge`, with the `ifVersion` just read)"
    )

    TESTS = (
        "Test runs use many workers and no memory cap: `ulimit -v unlimited`, "
        "`xvfb-run -a python -m pytest -n 32 --dist load`, with `CRAM_ORM_BUILD=never` "
        "and `OMP_NUM_THREADS`, `OPENBLAS_NUM_THREADS`, `MKL_NUM_THREADS` at 4 to 8, "
        "since the server has hundreds of cores"
    )


class BoardUpdateRules(Section):
    """
    How the goal board learns what changed.
    """

    CHECK_THE_TASKS = (
        "`experiments/scripts/robocasa_atomic_tasks/check_task_board.py --results DIR` "
        "reruns the atomic tasks' test suite and every task with the PandaOmron in "
        "physics over seeds 0 to 4; `--tasks A B` checks some tasks only and "
        "`--no-tests` leaves the test suite out. Run it in the container after "
        "fast forwarding it, detached, since it takes up to an hour"
    )

    WRITE_THE_CHECK = (
        "It writes `DIR/board_update.json`: merge its `board/state` part into "
        "`board/state` and set `board/checks` to its `board/checks` part. Keep a "
        "task's `action` and `note`: the check only sets `status` and `checked`"
    )

    COUNT_THE_CAMPAIGNS = (
        "`experiments/scripts/robocasa_atomic_tasks/campaign_progress.py DIRECTORY... "
        "--output FILE` counts the trials and successes of every campaign database "
        "below the directories; set `board/campaigns` to what it writes"
    )


# %% RoboCasa experiments: starting a task


class TaskStartRules(Section):
    """
    How work on one RoboCasa task begins.
    """

    READ_THE_BOARD = (
        "Read the task's entry on the board: its status per environment, the action "
        "that solves it, its note and the failures of the last check"
    )

    READ_THE_TASK = (
        "Read the task's class, the actions its `solve` uses and the tests that "
        "exercise them, and find the memory notes and earlier sessions on the task "
        "or its fixture"
    )

    RUN_IT_FIRST = (
        "Run the task over seeds 0 to 4 with `run_task.py` before changing anything, "
        "in parallel, and read each log's last exception: the failures say whether "
        "the task needs a new action, a parameter or a fix elsewhere"
    )

    PROPOSE_THEN_START = (
        "Tell the developer what fails and propose how to proceed: a live session to "
        "find the motion step by step, a campaign over the parameters of an action "
        "that works sometimes (`/stuck-task-campaign`), or a fix. Start the live "
        "session with `/cram-live-session`, as "
        "`live_kernel.py start --task NAME --seed N`"
    )


class RobocasaTaskSkill(Skill):
    """
    Starting work on one of RoboCasa's atomic tasks.
    """

    @classproperty
    def path(cls) -> Path:
        return Path(".claude/skills/robocasa-task/SKILL.md")

    @classproperty
    def description(cls) -> str:
        return (
            "Start work on one RoboCasa atomic task with the PandaOmron: read its "
            "board entry and code, run it over seeds, and propose a live session, a "
            "campaign or a fix. Invoke as /robocasa-task NAME. Use when the developer "
            "names a RoboCasa task to work on next."
        )

    @classproperty
    def allowed_tools(cls) -> list[AgentTool]:
        return [AgentTool.BASH, AgentTool.READ, AgentTool.GREP, AgentTool.GLOB]

    @classproperty
    def introduction(cls) -> str:
        return (
            "The developer names a RoboCasa task. Gather what is known about it, find "
            "out how it fails today, and propose the next step; perform no robot step "
            "before the developer agrees on how to proceed."
        )

    @classproperty
    def sections(cls) -> list[type[Section]]:
        return [RoboCasaPlacesRules, TaskStartRules, BoardUpdateRules]


# %% RoboCasa experiments: a live session becomes an action


class ActionFromCellsRules(Section):
    """
    How the cells that solved a task become code.
    """

    COLLECT_THE_CELLS = (
        "Collect the cells that made the task succeed from the session's history "
        "(`session.history`), without the cells reverted or only measured, and "
        "replay them once from the snapshot `composed` to confirm they still reach "
        "the goal"
    )

    WRITE_AN_ACTION = (
        "Turn them into an action or a step of the task's `solve` under the full "
        "`AGENTS.md` rules: name it for what the robot does, make every number a "
        "field with a docstring, reuse the actions the codebase has, and put "
        "fixture knowledge with the fixture's class"
    )

    TEST_IT = (
        "Add a test that performs the action in the task's episode in physics and "
        "asserts RoboCasa's success check, then run it and the atomic tasks' suite "
        "in the container"
    )

    COMMIT_PUSH_AND_CHECK = (
        "Commit on `robocasa-experiments`, push to the fork, fast forward the "
        "container, then run `check_task_board.py --tasks NAME --no-tests` and write "
        "its result to the board, with the action's name in the task's `action`"
    )


class LiveSessionToActionSkill(Skill):
    """
    Turning a live session that solved a RoboCasa task into code.
    """

    @classproperty
    def path(cls) -> Path:
        return Path(".claude/skills/live-session-to-action/SKILL.md")

    @classproperty
    def description(cls) -> str:
        return (
            "Turn the cells of a live session that solved a RoboCasa task into an "
            "action or a step of the task's solve, test it, commit and push it, and "
            "update the goal board. Use when the developer says a live session "
            "worked and should become code."
        )

    @classproperty
    def allowed_tools(cls) -> list[AgentTool]:
        return [AgentTool.BASH, AgentTool.READ, AgentTool.WRITE, AgentTool.EDIT]

    @classproperty
    def introduction(cls) -> str:
        return (
            "A live session (`/cram-live-session`) reached the task's goal. Its cells "
            "are throwaway; what proved itself moves into the codebase."
        )

    @classproperty
    def sections(cls) -> list[type[Section]]:
        return [RoboCasaPlacesRules, ActionFromCellsRules, BoardUpdateRules]


# %% RoboCasa experiments: a campaign when a task is stuck


class StuckTaskDiagnosisRules(Section):
    """
    How to tell whether a stuck task needs other numbers or other steps.
    """

    COLLECT_THE_FAILURES = (
        "List how the task's runs and trials failed so far, by seed: the last "
        "exception of each log, the board's failures and what the live sessions "
        "found"
    )

    NUMBERS_OR_STRUCTURE = (
        "Decide with the developer whether it is a numbers problem or a structure "
        "problem. Numbers: the same steps succeed in some seeds or trials and fail "
        "on a distance, a margin or a pose. Structure: every variant fails at the "
        "same step, or succeeding needs a step the plan lacks (a regrasp, letting "
        "go, approaching from the other side)"
    )

    STRUCTURE_FIRST = (
        "For a structure problem, add the missing step kind to the plan, in a live "
        "session first, before any campaign: a campaign only tunes the steps it is "
        "given"
    )


class CampaignRules(Section):
    """
    How a campaign over a plan's parameters is set up and read.
    """

    FOLLOW_THE_EXISTING_CAMPAIGNS = (
        "Model the trial as the existing campaigns do (`oven_rack_trials.py`, "
        "`open_oven_door_trials.py`, `counter_to_oven_trials.py`, run by "
        "`experiments/scripts/robocasa_atomic_tasks/run_*_campaign.py`): a setup, "
        "a parameter space of the action's fields with honest ranges, and a "
        "performer, every trial kept in a SQLite database"
    )

    ONE_CAMPAIGN_PER_SEED = (
        "Run one campaign per RoboCasa seed with the same `--draw-seed`, so every "
        "seed tries the same parameters, each into its own database, with many "
        "workers"
    )

    READ_THE_DATABASES = (
        "Watch progress with `campaign_progress.py` and write it to the board's "
        "`board/campaigns`. Read which parameters succeed from the databases, move "
        "the action's defaults there, and confirm them with `run_task.py` over the "
        "seeds before committing"
    )


class StuckTaskCampaignSkill(Skill):
    """
    Getting a RoboCasa task unstuck with a trial campaign.
    """

    @classproperty
    def path(cls) -> Path:
        return Path(".claude/skills/stuck-task-campaign/SKILL.md")

    @classproperty
    def description(cls) -> str:
        return (
            "Decide whether a stuck RoboCasa task needs other parameters or other "
            "steps, and run a trial campaign over an action's parameters when it is "
            "the numbers. Use when a task succeeds only in some seeds, a live session "
            "keeps failing at the same step, or the developer asks for a campaign."
        )

    @classproperty
    def allowed_tools(cls) -> list[AgentTool]:
        return [AgentTool.BASH, AgentTool.READ, AgentTool.WRITE, AgentTool.EDIT]

    @classproperty
    def introduction(cls) -> str:
        return (
            "A campaign draws the parameters of one plan over and over and keeps "
            "every trial; it finds numbers, not missing steps. Diagnose first, then "
            "campaign only what the numbers can fix."
        )

    @classproperty
    def sections(cls) -> list[type[Section]]:
        return [
            RoboCasaPlacesRules,
            StuckTaskDiagnosisRules,
            CampaignRules,
            BoardUpdateRules,
        ]


# %% RoboCasa experiments: workarounds become upstream issues


class WorkaroundIssueRules(Section):
    """
    How a workaround on the experiments branch is reported upstream.
    """

    RECOGNISE_A_WORKAROUND = (
        "A workaround is a change on `robocasa-experiments` that patches around a "
        "fault in a package other than `experiments`: a clamp, a skipped check, a "
        "monkeypatch, a loosened tolerance, a copy of a fixed function"
    )

    MARK_IT = (
        "Mark it where it is with a comment naming the fault and, once it exists, "
        "the issue"
    )

    DRAFT_THE_ISSUE = (
        "Draft an issue for cram2 with the repository's bug report form: what fails, "
        "a minimal reproduction without RoboCasa where one exists, the root cause "
        "when known, and the workaround's commit on the fork"
    )

    ASK_BEFORE_OPENING = (
        "Show the developer the draft and open it on cram2 only once they agree; "
        "list workarounds still without an issue when the session ends"
    )


class WorkaroundToUpstreamIssueSkill(Skill):
    """
    Reporting a workaround made on the experiments branch as an issue on cram2.
    """

    @classproperty
    def path(cls) -> Path:
        return Path(".claude/skills/workaround-to-upstream-issue/SKILL.md")

    @classproperty
    def description(cls) -> str:
        return (
            "Turn a workaround committed on robocasa-experiments for a fault in "
            "another CRAM package into a drafted cram2 issue. Use right after "
            "committing such a workaround, or when asked which workarounds still "
            "lack an issue."
        )

    @classproperty
    def allowed_tools(cls) -> list[AgentTool]:
        return [AgentTool.BASH, AgentTool.READ, AgentTool.GREP]

    @classproperty
    def introduction(cls) -> str:
        return (
            "The experiments branch keeps working by patching around faults in "
            "CRAM's packages. Each such patch is a fault every CRAM user meets; "
            "it gets an issue upstream so it is fixed there and the patch can go."
        )

    @classproperty
    def sections(cls) -> list[type[Section]]:
        return [RoboCasaPlacesRules, WorkaroundIssueRules]


# %% RoboCasa experiments: merging cram2 main


class MainMergeRules(Section):
    """
    How cram2 main is merged into the experiments branch, on demand.
    """

    ONLY_ON_DEMAND = "Merge only when the developer asks; never schedule it"

    KEEP_A_BASELINE = (
        "Before merging, run the atomic tasks' suite at the branch's current commit "
        "in a worktree of it, or reuse the last check's `tests.xml`, so failures "
        "after the merge can be told apart from failures before it"
    )

    MERGE_IN_THIS_CHECKOUT = (
        "Fetch the fork and cram2, merge cram2 `main` into `robocasa-experiments` in "
        "this checkout, and resolve conflicts keeping main's API: adapt the "
        "experiments code to renamed or moved CRAM code rather than reverting main"
    )

    REGENERATE_AND_TEST = (
        "Apply the merge in the container, run `scripts/regenerate_all_orm.py` there, "
        "then the atomic tasks' suite and `check_task_board.py`; never regenerate "
        "the ORM with a worktree's source directories on `PYTHONPATH`"
    )

    COMPARE_AND_REPORT = (
        "Fix what the merge broke, one commit per cause; report failures that the "
        "baseline already had separately, and new faults in CRAM's packages through "
        "`/workaround-to-upstream-issue`. Push, fast forward the container and "
        "write the check to the board"
    )


class MergeMainSkill(Skill):
    """
    Merging cram2 main into the RoboCasa experiments branch.
    """

    @classproperty
    def path(cls) -> Path:
        return Path(".claude/skills/merge-main/SKILL.md")

    @classproperty
    def description(cls) -> str:
        return (
            "Merge cram2 main into the fork's robocasa-experiments branch, compare "
            "the tests and tasks against the state before the merge, fix what broke, "
            "and update the goal board. Use when the developer asks to merge main."
        )

    @classproperty
    def allowed_tools(cls) -> list[AgentTool]:
        return [AgentTool.BASH, AgentTool.READ, AgentTool.WRITE, AgentTool.EDIT]

    @classproperty
    def introduction(cls) -> str:
        return (
            "Main moves fast; the experiments branch follows it when the developer "
            "decides. A merge is done when the suite and the board show nothing worse "
            "than before it, or every regression is explained."
        )

    @classproperty
    def sections(cls) -> list[type[Section]]:
        return [RoboCasaPlacesRules, MainMergeRules, BoardUpdateRules]
