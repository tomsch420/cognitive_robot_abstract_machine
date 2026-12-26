"""
Tests of encoding the symbolic columns of a frame.
"""

from __future__ import annotations

import numpy as np
import pandas as pd
import pytest
from krrood.random_events.set import Set
from krrood.random_events.variable import Symbolic

from krrood.probabilistic_models.learning.structure.symbolic_column import (
    SymbolicColumn,
)


@pytest.fixture
def letter() -> Symbolic:
    """
    A variable over three letters.
    """
    return Symbolic(name="letter", domain=Set.from_iterable(iterable=["a", "b", "c"]))


def test_every_value_becomes_its_position_in_the_domain(letter):
    """
    The positions are those of the domain, whichever values the column holds and
    whatever order they come in.
    """
    column = SymbolicColumn(variable=letter, values=pd.Series(["c", "a", "c"]))

    np.testing.assert_array_equal(column.element_indices(), [2, 0, 2])


@pytest.mark.parametrize("value", ["d", None])
def test_a_value_outside_the_domain_is_rejected(letter, value):
    """
    A value the variable does not range over, a missing one included, raises instead of
    getting a position.
    """
    column = SymbolicColumn(variable=letter, values=pd.Series(["a", value]))

    with pytest.raises(KeyError):
        column.element_indices()
