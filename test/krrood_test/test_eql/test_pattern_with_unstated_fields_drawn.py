"""
Positional arguments of a pattern, and copies of patterns.
"""

from __future__ import annotations

import pytest

from krrood.entity_query_language.exceptions import (
    PatternWithConditionsCopied,
    PositionalArgumentsInMatchPattern,
)
from krrood.entity_query_language.factories import a

from ..dataset.throwing_trials import ReleasePoint, ThrowParameters


def throw_pattern():
    """
    :return: A pattern of throw parameters that states a nested pattern of the release.
    """
    return a(ThrowParameters)(release=a(ReleasePoint)())


# %% positional arguments


def test_another_positional_argument_is_no_pattern():
    with pytest.raises(PositionalArgumentsInMatchPattern):
        a(ThrowParameters)(3.0)


# %% copies of patterns


def test_a_copy_of_a_resolved_pattern_is_unresolved():
    pattern = throw_pattern()
    pattern.resolve()
    copy = pattern._pattern_copy_(replaced_values={})
    assert not copy._resolved_
    assert not copy._kwargs_["release"]._resolved_
    assert copy._kwargs_["release"] is not pattern._kwargs_["release"]


def test_a_copy_takes_the_replaced_values():
    copy = throw_pattern()._pattern_copy_(replaced_values={"speed": 2.0})
    assert copy._kwargs_["speed"] == 2.0
    assert "angle" not in copy._kwargs_


def test_copying_a_pattern_with_conditions_raises():
    pattern = throw_pattern()
    pattern.where(pattern.speed > 1.0)
    with pytest.raises(PatternWithConditionsCopied):
        pattern._pattern_copy_(replaced_values={})


def test_a_copy_does_without_the_conditions_its_pattern_satisfies():
    pattern = throw_pattern()
    pattern.where(pattern.speed > 1.0)
    copy = pattern._pattern_copy_(
        replaced_values={"speed": 2.0},
        satisfied_conditions=tuple(pattern._where_conditions_),
    )
    assert copy._kwargs_["speed"] == 2.0
    assert copy._where_conditions_ == []
