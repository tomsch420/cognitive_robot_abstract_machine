"""
Fields a pattern does not state: ``...`` stands only for elements of a list, a selective
backend reads an unstated field as any value, and a generative backend draws it as its
treatment of unstated fields says.
"""

from __future__ import annotations

import pytest

from krrood.entity_query_language.backends import (
    EntityQueryLanguageBackend,
    EntityQueryLanguageGenerativeBackend,
)
from krrood.entity_query_language.exceptions import (
    EllipsisOutsideOfList,
    UnstatedFieldCannotBeDrawn,
)
from krrood.entity_query_language.factories import a, variable
from krrood.entity_query_language.query.unstated_fields import UnstatedFieldTreatment

from ..dataset.unstated_fields import (
    Bulb,
    Colour,
    DefaultColouredLamp,
    Lamp,
    LampShelf,
    LitShelf,
    Torch,
)

# %% ... stands only for elements of a list


def test_ellipsis_for_a_field_is_rejected():
    with pytest.raises(EllipsisOutsideOfList):
        a(Lamp)(colour=...)


def test_a_positional_ellipsis_is_rejected():
    with pytest.raises(EllipsisOutsideOfList):
        a(Lamp)(...)


# %% selective backends


def test_a_selective_backend_reads_an_unstated_field_as_any_value():
    lamps = [
        Lamp(colour=Colour.RED, brightness=2.0),
        Lamp(colour=Colour.GREEN, brightness=2.0),
        Lamp(colour=Colour.GREEN, brightness=3.0),
    ]
    query = a(Lamp)(brightness=2.0).from_(domain=lamps)
    assert list(query.evaluate(backend=EntityQueryLanguageBackend())) == lamps[:2]


# %% generative backends


def test_a_generative_backend_draws_every_unstated_field_it_can_draw():
    lamps = list(
        a(Lamp)(brightness=2.0).evaluate(backend=EntityQueryLanguageGenerativeBackend())
    )
    assert {lamp.colour for lamp in lamps} == set(Colour)
    assert {lamp.label for lamp in lamps} == {Lamp(colour=Colour.RED).label}


def test_drawing_every_field_draws_a_field_with_a_default():
    lamps = list(
        a(DefaultColouredLamp)().evaluate(
            backend=EntityQueryLanguageGenerativeBackend()
        )
    )
    assert {lamp.colour for lamp in lamps} == set(Colour)


def test_keeping_defaults_keeps_the_default_of_an_unstated_field():
    backend = EntityQueryLanguageGenerativeBackend(
        unstated_field_treatment=UnstatedFieldTreatment.KEEP_DEFAULTS
    )
    lamps = list(a(DefaultColouredLamp)().evaluate(backend=backend))
    assert [lamp.colour for lamp in lamps] == [DefaultColouredLamp().colour]


def test_an_unstated_field_that_cannot_be_drawn_and_has_no_default_raises():
    with pytest.raises(UnstatedFieldCannotBeDrawn):
        list(a(Bulb)().evaluate(backend=EntityQueryLanguageGenerativeBackend()))


def test_the_unstated_fields_of_a_nested_pattern_are_drawn():
    shelves = list(
        a(LampShelf)(lamp=a(Lamp)(brightness=2.0)).evaluate(
            backend=EntityQueryLanguageGenerativeBackend()
        )
    )
    assert {(shelf.colour, shelf.lamp.colour) for shelf in shelves} == {
        (shelf_colour, lamp_colour) for shelf_colour in Colour for lamp_colour in Colour
    }


def test_the_unstated_fields_of_a_factory_that_is_no_dataclass_are_drawn():
    torches = list(a(Torch)().evaluate(backend=EntityQueryLanguageGenerativeBackend()))
    assert {torch.colour for torch in torches} == set(Colour)


def test_the_unstated_fields_of_a_resolved_pattern_are_drawn():
    lamp = a(Lamp)(brightness=2.0)
    lamp.resolve()
    lamps = list(lamp.evaluate(backend=EntityQueryLanguageGenerativeBackend()))
    assert {lamp.colour for lamp in lamps} == set(Colour)


def test_a_field_stated_as_a_variable_is_not_drawn():
    lamps = list(
        a(Lamp)(colour=variable(Colour, [Colour.GREEN])).evaluate(
            backend=EntityQueryLanguageGenerativeBackend()
        )
    )
    assert [lamp.colour for lamp in lamps] == [Colour.GREEN]


def test_an_unstated_field_holding_a_dataclass_is_drawn_as_a_nested_pattern():
    shelves = list(
        a(LampShelf)().evaluate(backend=EntityQueryLanguageGenerativeBackend())
    )
    assert {(shelf.colour, shelf.lamp.colour) for shelf in shelves} == {
        (shelf_colour, lamp_colour) for shelf_colour in Colour for lamp_colour in Colour
    }


def test_an_unstated_field_holding_a_dataclass_with_a_default_keeps_it():
    shelves = list(
        a(LitShelf)().evaluate(backend=EntityQueryLanguageGenerativeBackend())
    )
    assert {shelf.colour for shelf in shelves} == set(Colour)
    assert [shelf.lamp for shelf in shelves] == [
        LitShelf(colour=shelf.colour).lamp for shelf in shelves
    ]
