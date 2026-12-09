"""
The fields a pattern does not state, and the treatments of them when instances of the
pattern are generated.
"""

from __future__ import annotations

import enum
from dataclasses import dataclass

# %% unstated fields


class UnstatedFieldTreatment(enum.Enum):
    """
    What generating instances of a pattern does with a field the pattern does not state
    and that has a default.
    """

    DRAW_EVERY_FIELD = enum.auto()
    """
    The field is drawn like a field without a default.
    """

    KEEP_DEFAULTS = enum.auto()
    """
    The field keeps its default.
    """


@dataclass(kw_only=True, frozen=True)
class UnstatedField:
    """
    A field that the factory of a pattern takes and the pattern does not state.
    """

    owner_type: type
    """
    The class the pattern builds.
    """

    name: str
    """
    The name of the field.
    """

    value_type: type | None
    """
    The type of the field's value, of its elements for a collection; ``None`` if it is
    not known.
    """

    holds_collection: bool
    """
    Whether the field holds a collection of values.
    """

    has_default: bool
    """
    Whether the factory has a default for the field.
    """

    holds_dataclass: bool
    """
    Whether the field holds an instance of a dataclass, which is drawn as a nested
    pattern of that dataclass if the field has no default.
    """
