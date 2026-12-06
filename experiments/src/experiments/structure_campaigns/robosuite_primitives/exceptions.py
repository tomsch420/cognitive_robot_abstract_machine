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
