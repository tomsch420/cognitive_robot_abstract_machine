"""
Conditions of a query that leaves its structure open, on the classes of the parts at the
positions of its relations and on the values of its parameters.
"""

from __future__ import annotations

import functools
import operator
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from functools import cached_property

from typing_extensions import TYPE_CHECKING

from krrood.entity_query_language.core.base_expressions import SymbolicExpression
from krrood.entity_query_language.core.mapped_variable import (
    Attribute,
    IndexByValue,
    MappedVariable,
)
from krrood.entity_query_language.core.variable import InstantiatedVariable, Literal
from krrood.entity_query_language.factories import type_
from krrood.entity_query_language.operators.comparator import Comparator
from krrood.entity_query_language.predicate import HasType
from krrood.parametrization.random_events_translator import (
    WhereExpressionToRandomEventTranslator,
)
from krrood.random_events.product_algebra import Event, SimpleEvent
from krrood.random_events.set import SetElement
from krrood.random_events.variable import Variable

if TYPE_CHECKING:
    from krrood.probabilistic_models.probabilistic_circuit.relational.relational_probabilistic_circuit import (
        ExchangeableDistributionTemplate,
    )

# %% positions of parts


@dataclass(kw_only=True)
class PartPosition:
    """
    A position in a relation, counted from 0.
    """

    relation_name: str
    """
    The name of the relation.
    """

    index: int
    """
    The index of the position.
    """

    def is_past_the_last_part(
        self, *, part_classes: Mapping[str, Sequence[type]]
    ) -> bool:
        """
        :param part_classes: The classes of the parts of some relations, in order, keyed
            by the name of the relation.
        :return: Whether the relation of the position is among them and has no part at
            the position.
        """
        return self.relation_name in part_classes and self.index >= len(
            part_classes[self.relation_name]
        )


# %% translating the conditions of a structure


@dataclass(kw_only=True)
class StructureConditionTranslator(WhereExpressionToRandomEventTranslator):
    """
    Translates the conditions of a query into an event over the classes of the parts at
    the positions of its relations and the parameters it compares with literals.

    A part class is constrained by ``type_(throw.steps[0]) == WindUp``, its inequality,
    or ``HasType(variable=throw.steps[0], types_=Movement)``, which admits subclasses.
    """

    owner_class: type
    """
    The class whose relations the conditions constrain.
    """

    templates: dict[str, ExchangeableDistributionTemplate]
    """
    The fitted template of every relation of :attr:`owner_class`, keyed by its name.
    """

    def translates(self, *, expression: SymbolicExpression) -> bool:
        """
        Unlike :meth:`WhereExpressionToRandomEventTranslator.translates`, also
        translates the conditions on the class of a part at a position.
        """
        return (
            self.is_part_class_comparison(expression=expression)
            or self.is_part_class_membership(expression=expression)
            or super().translates(expression=expression)
        )

    def is_part_class_comparison(self, *, expression: SymbolicExpression) -> bool:
        """
        :param expression: A part of the conditions.
        :return: Whether it compares the class of a part at a position with a class,
            for equality or inequality.
        """
        return (
            isinstance(expression, Comparator)
            and expression.operation in (operator.eq, operator.ne)
            and isinstance(expression.right, Literal)
            and isinstance(expression.right._value_, type)
            and self.position_of(subject=expression.left) is not None
        )

    def is_part_class_membership(self, *, expression: SymbolicExpression) -> bool:
        """
        :param expression: A part of the conditions.
        :return: Whether it is a :class:`~krrood.entity_query_language.predicate.HasType`
            of a part at a position.
        """
        return (
            isinstance(expression, InstantiatedVariable)
            and isinstance(expression._declared_factory_, type)
            and issubclass(expression._declared_factory_, HasType)
            and self.position_of(subject=expression) is not None
        )

    def subject_of(self, *, condition: SymbolicExpression) -> SymbolicExpression:
        """
        Unlike :meth:`WhereExpressionToRandomEventTranslator.subject_of`, a
        :class:`~krrood.entity_query_language.predicate.HasType` is its own subject.
        """
        if self.is_part_class_membership(expression=condition):
            return condition
        return super().subject_of(condition=condition)

    def random_variable_of(self, *, subject: SymbolicExpression) -> Variable:
        """
        Unlike :meth:`WhereExpressionToRandomEventTranslator.random_variable_of`, gives
        the class of a part the variable of its position, as
        :meth:`ExchangeableRelation.position_variables` gives it.
        """
        position = self.position_of(subject=subject)
        if position is None:
            return super().random_variable_of(subject=subject)
        return self.templates[position.relation_name].relation.position_variables(
            number_of_positions=position.index + 1
        )[position.index]

    def position_of(self, *, subject: SymbolicExpression) -> PartPosition | None:
        """
        :param subject: The subject of a condition.
        :return: The position of the part whose class the subject is, or of which it
            is a :class:`~krrood.entity_query_language.predicate.HasType`; ``None``
            for any other subject.
        """
        if not isinstance(subject, InstantiatedVariable):
            return None
        if subject._declared_factory_ is type_:
            (part,) = subject._kwargs_.values()
            return self.position_of_part(part=part)
        if isinstance(subject._declared_factory_, type) and issubclass(
            subject._declared_factory_, HasType
        ):
            return self.position_of_part(part=subject._kwargs_["variable"])
        return None

    def position_of_part(self, *, part: SymbolicExpression) -> PartPosition | None:
        """
        :param part: An expression.
        :return: The position, if the expression is the part at a position counted
            from the start of a relation of :attr:`owner_class`.
        """
        if (
            not isinstance(part, IndexByValue)
            or type(part._key_) is not int
            or part._key_ < 0
        ):
            return None
        relation = part._child_
        if (
            not isinstance(relation, Attribute)
            or relation._owner_class_ is not self.owner_class
            or relation._attribute_name_ not in self.templates
        ):
            return None
        return PartPosition(relation_name=relation._attribute_name_, index=part._key_)

    def position_holding(self, *, subject: SymbolicExpression) -> PartPosition | None:
        """
        :param subject: An attribute a condition compares with a literal.
        :return: The position of the part the attribute belongs to; ``None`` for an
            attribute of no part at a position.
        """
        while isinstance(subject, MappedVariable):
            position = self.position_of_part(part=subject)
            if position is not None:
                return position
            subject = subject._child_
        return None

    def _translate_expression(self, *, expression: SymbolicExpression) -> Event:
        """
        Unlike :meth:`WhereExpressionToRandomEventTranslator._translate_expression`,
        also translates a :class:`~krrood.entity_query_language.predicate.HasType` of a
        part at a position.
        """
        if not self.is_part_class_membership(expression=expression):
            return super()._translate_expression(expression=expression)
        variable = self.variables[expression]
        relation = self.templates[self.positions[variable].relation_name].relation
        types_ = expression._kwargs_["types_"]
        admitted = [
            variable.make_value(value=part_class)
            for part_class in relation.part_classes
            if issubclass(part_class, types_)
        ]
        if not admitted:
            return self.impossible_event()
        result = self.unconstrained_simple_event()
        result[variable] &= functools.reduce(operator.or_, admitted)
        return result.as_composite_set()

    @cached_property
    def positions(self) -> dict[Variable, PartPosition]:
        """
        The position of the part whose class every variable of the conditions on part
        classes stands for.
        """
        return {
            variable: self.position_of(subject=subject)
            for subject, variable in self.variables.items()
            if self.position_of(subject=subject) is not None
        }

    @cached_property
    def parameter_positions(self) -> dict[Variable, PartPosition | None]:
        """
        The position of the part every parameter variable of the conditions belongs to;
        ``None`` for a parameter of the owner itself.
        """
        return {
            variable: self.position_holding(subject=subject)
            for subject, variable in self.variables.items()
            if variable not in self.positions
        }

    @cached_property
    def event(self) -> Event:
        """
        The event that holds exactly where the conditions hold.
        """
        return self.translate()

    def admits(self, *, part_classes: Mapping[str, Sequence[type]]) -> bool:
        """
        :param part_classes: The classes of the parts of some relations, in order, keyed
            by the name of the relation.
        :return: Whether a structure whose parts of these relations are of these classes
            can satisfy the conditions for some value of its parameters.
        """
        if self.conditions_root is None:
            return True
        return any(
            self.simple_set_admits(simple_set=simple_set, part_classes=part_classes)
            for simple_set in self.event.simple_sets
        )

    def simple_set_admits(
        self, *, simple_set: SimpleEvent, part_classes: Mapping[str, Sequence[type]]
    ) -> bool:
        """
        :param simple_set: A simple set of :attr:`event`.
        :param part_classes: The classes of the parts of some relations, in order, keyed
            by the name of the relation.
        :return: Whether the simple set holds the classes at the positions of these
            relations and constrains no parameter of a part they lack.
        """
        return all(
            simple_set[variable].contains(
                item=self.class_at(variable=variable, part_classes=part_classes)
            )
            for variable in simple_set.variables
            if variable in self.positions
            and self.positions[variable].relation_name in part_classes
        ) and all(
            simple_set[variable].complement().is_empty()
            for variable in simple_set.variables
            if variable in self.parameter_positions
            and self.parameter_positions[variable] is not None
            and self.parameter_positions[variable].is_past_the_last_part(
                part_classes=part_classes
            )
        )

    def parameter_condition(
        self, *, part_classes: Mapping[str, Sequence[type]]
    ) -> Event | None:
        """
        :param part_classes: The classes of the parts of every relation of a structure
            the conditions :meth:`admit <admits>`, in order, keyed by the name of the
            relation.
        :return: The event over the parameters of the structure that holds exactly
            where the conditions hold for it; ``None`` if it holds everywhere.

        .. note:: A condition on a parameter of a part the structure lacks does not
            hold, negated or not.
        """
        parameters = [
            variable
            for variable, position in self.parameter_positions.items()
            if position is None
            or not position.is_past_the_last_part(part_classes=part_classes)
        ]
        if not parameters:
            return None
        condition = functools.reduce(
            operator.or_,
            (
                SimpleEvent.from_data(
                    {variable: simple_set[variable] for variable in parameters}
                ).as_composite_set()
                for simple_set in self.event.simple_sets
                if self.simple_set_admits(
                    simple_set=simple_set, part_classes=part_classes
                )
            ),
        )
        if condition.complement().is_empty():
            return None
        return condition

    def class_at(
        self, *, variable: Variable, part_classes: Mapping[str, Sequence[type]]
    ) -> SetElement:
        """
        :param variable: The variable of a position of a relation in ``part_classes``.
        :param part_classes: The classes of the parts of some relations, in order, keyed
            by the name of the relation.
        :return: The value of the variable: the class of the part at its position.
        """
        position = self.positions[variable]
        classes = part_classes[position.relation_name]
        relation = self.templates[position.relation_name].relation
        value = relation.positions_of_part_classes(
            part_classes=classes,
            number_of_positions=max(position.index, len(classes)) + 1,
        )[position.index]
        return variable.make_value(value=value).simple_sets[0]
