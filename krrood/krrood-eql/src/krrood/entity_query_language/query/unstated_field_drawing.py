"""
Drawing the fields a pattern does not state when instances of the pattern are generated.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass

from krrood.entity_query_language.exceptions import UnstatedFieldCannotBeDrawn
from krrood.entity_query_language.operators.core_logical_operators import (
    OR,
    flatten_operands,
)
from krrood.entity_query_language.query.match import Match
from krrood.entity_query_language.query.unstated_fields import (
    UnstatedField,
    UnstatedFieldTreatment,
)

# %% drawing unstated fields


@dataclass(kw_only=True)
class UnstatedFieldDrawing(ABC):
    """
    Generating instances of patterns, which draws the fields a pattern does not state.
    """

    unstated_field_treatment: UnstatedFieldTreatment = (
        UnstatedFieldTreatment.DRAW_EVERY_FIELD
    )
    """
    What happens to an unstated field that has a default, in a pattern whose fields were
    not drawn before; a pattern's fields are drawn once.
    """

    @abstractmethod
    def can_draw(self, *, unstated_field: UnstatedField) -> bool:
        """
        :param unstated_field: A field a pattern does not state.
        :return: Whether values of the field can be drawn.
        """

    def draws(
        self, *, unstated_field: UnstatedField, treatment: UnstatedFieldTreatment
    ) -> bool:
        """
        :param unstated_field: A field a pattern does not state.
        :param treatment: The treatment of unstated fields that holds for the pattern.
        :return: Whether the field is drawn, a field holding a dataclass as a nested
            pattern if it has no default; a field that is not drawn keeps its default.
        :raises UnstatedFieldCannotBeDrawn: If the field can be neither drawn nor left
            to its default.
        """
        if (
            unstated_field.has_default
            and treatment is UnstatedFieldTreatment.KEEP_DEFAULTS
        ):
            return False
        if unstated_field.holds_dataclass:
            return not unstated_field.has_default
        if self.can_draw(unstated_field=unstated_field):
            return True
        if unstated_field.has_default:
            return False
        raise UnstatedFieldCannotBeDrawn(
            owner_type=unstated_field.owner_type, field_name=unstated_field.name
        )

    def draw_unstated_fields(self, *, pattern: Match | OR) -> None:
        """
        Leave every field that the pattern, or any alternative of it that is a pattern,
        does not state and that :meth:`draws` to be drawn, in nested patterns too.

        :param pattern: A pattern, or alternatives of patterns.
        """
        for alternative in flatten_operands(pattern, OR):
            if isinstance(alternative, Match):
                alternative._draw_unstated_fields_(drawing=self)
