"""
Read how far the trial campaigns have got from the databases they keep their trials in,
and write the RoboCasa goal board's ``board/campaigns`` document.

Run with::

    python experiments/scripts/robocasa_atomic_tasks/campaign_progress.py /root/work /root/live_logs --output campaigns.json

Every SQLite database (``*.sqlite``) found below the given directories with a table of
trials, one that has a ``succeeded`` column, is listed.
"""

from __future__ import annotations

import argparse
import json
from datetime import datetime
from pathlib import Path

from experiments.robocasa_atomic_tasks.task_board import CampaignProgress

# %% the command line

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("directories", nargs="+", type=Path)
parser.add_argument("--output", type=Path, default=Path("campaigns.json"))
arguments = parser.parse_args()

# %% reading the databases

progresses = [
    progress
    for directory in arguments.directories
    for database in sorted(directory.rglob("*.sqlite"))
    if (progress := CampaignProgress.from_database(database)) is not None
]
arguments.output.write_text(
    json.dumps(
        {
            "updated": datetime.now().strftime("%Y-%m-%d %H:%M"),
            "campaigns": [progress.board_entry() for progress in progresses],
        },
        indent=2,
    )
)
for progress in progresses:
    print(
        f"{progress.succeeded:5} of {progress.trials:5} succeeded  "
        f"{progress.last_change}  {progress.database}"
    )
