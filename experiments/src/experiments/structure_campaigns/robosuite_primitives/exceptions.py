"""
Errors of manipulation campaigns on primitives.
"""

from __future__ import annotations

from dataclasses import dataclass

from krrood.exceptions import DataclassException

from experiments.structure_campaigns.robosuite_primitives.primitives import (
    PrimitiveKind,
)

# %% bounds of the primitives


@dataclass(kw_only=True)
class NoBoundsOfPrimitiveKindError(DataclassException):
    """
    Raised when a structure space holds no bounds of a kind of primitive it is asked
    about.
    """

    kind: PrimitiveKind
    """
    The kind asked about.
    """

    def error_message(self) -> str:
        return f"The structure space has no bounds of primitives of kind '{self.kind}'."

    def suggest_correction(self) -> str:
        return "Give the structure space bounds of every kind of primitive it draws."


@dataclass(kw_only=True)
class TooManyPrimitivesForSlotsError(DataclassException):
    """
    Raised when a structure space allows more primitives than the flat parameters have
    slots for.
    """

    maximum_number_of_steps: int
    """
    How many primitives the structure space allows.
    """

    number_of_slots: int
    """
    How many slots the flat parameters have.
    """

    def error_message(self) -> str:
        return (
            f"The structure space allows {self.maximum_number_of_steps} primitives, but "
            f"the flat parameters have only {self.number_of_slots} slots."
        )

    def suggest_correction(self) -> str:
        return f"Allow at most {self.number_of_slots} primitives."
