"""
Tests of putting what RoboCasa's fixtures remember back to an earlier moment.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import pytest

pytest.importorskip("robosuite", reason="robosuite is not installed")

from experiments.robocasa_atomic_tasks.judge import FixtureStates

# %% a kitchen with an appliance that remembers whether it is on


@dataclass
class SwitchedFixture:
    """
    Mimics an appliance that remembers whether it was switched on.
    """

    turned_on: bool = False
    """
    Whether it was switched on.
    """


@dataclass
class KitchenOfSwitchedFixtures:
    """
    Mimics a RoboCasa environment whose only contents are its fixtures.
    """

    fixtures: dict[str, SwitchedFixture] = field(default_factory=dict)
    """
    The fixtures of the kitchen, by name.
    """


# %% restoring


def test_a_switched_on_fixture_is_off_again_after_restoring():
    appliance = SwitchedFixture()
    states = FixtureStates(
        environment=KitchenOfSwitchedFixtures(fixtures={"appliance": appliance})
    )
    appliance.turned_on = True

    states.restore()

    assert not appliance.turned_on
