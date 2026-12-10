"""
The features a model tells apart the objects of an entity class by: objects of a world
that a pattern refers to rather than builds, so a value of such a field is chosen among
the objects of the current world instead of constructed.
"""

from __future__ import annotations

import functools
from abc import ABC, abstractmethod
from dataclasses import dataclass

from typing_extensions import Any, Generic, TypeVar

from krrood.entity_query_language.core.mapped_variable import MappedVariable
from krrood.entity_query_language.core.variable import Variable
from krrood.patterns.classproperty import classproperty
from krrood.patterns.specificity_ranking import concrete_subclasses
from krrood.patterns.subclass_safe_generic import SubClassSafeGeneric

TEntity = TypeVar("TEntity", bound=object)
"""
The class whose objects an :class:`EntityFeatures` describes.
"""

# %% features of entities


@dataclass(kw_only=True)
class EntityFeatures(Generic[TEntity], SubClassSafeGeneric, ABC):
    """
    The attributes a model learns of the objects of an entity class, in place of the
    objects they lead to, which a model never learns as parts of what it builds.

    A subclass binds ``TEntity`` and names the attributes in :attr:`attribute_paths`; it
    describes the subclasses of its entity class too.
    """

    @classproperty
    @abstractmethod
    def attribute_paths(cls) -> tuple[tuple[str, ...], ...]:
        """
        The names of the attributes that lead from an entity to every feature.
        """

    @classmethod
    @functools.cache
    def find_declaration(cls, *, entity_class: type) -> type[EntityFeatures] | None:
        """
        :param entity_class: A class.
        :return: The features of the most specific ancestor of the class that has
            features declared; ``None`` if the class is no entity class.
        """
        subclasses = concrete_subclasses(EntityFeatures)
        for ancestor in entity_class.__mro__:
            for subclass in subclasses:
                if (
                    subclass.get_type_of_generic_parameter(parameter=TEntity)
                    is ancestor
                ):
                    return subclass
        return None

    @classmethod
    def features_of(
        cls, *, entity: TEntity, symbolic_entity: Variable | MappedVariable
    ) -> list[MappedVariable]:
        """
        :param entity: An entity.
        :param symbolic_entity: The symbolic variable that stands for the entity.
        :return: A symbolic variable for every feature, typed by the entity's value.
        """
        result = []
        for attribute_path in cls.attribute_paths:
            feature = functools.reduce(getattr, attribute_path, symbolic_entity)
            feature._type_ = type(functools.reduce(getattr, attribute_path, entity))
            result.append(feature)
        return result
