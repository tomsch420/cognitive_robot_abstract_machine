"""
Markov chains over the parts of ordered relations: a relational, EQL-grounded template
for hidden Markov models expressed as probabilistic circuits, and a chain over the
concrete classes of the parts.
"""

from __future__ import annotations

import itertools
from collections import Counter
from collections.abc import Sequence
from dataclasses import dataclass, field
from functools import cached_property

import numpy as np
import numpy.typing as npt
from sortedcontainers import SortedSet
from typing_extensions import TYPE_CHECKING

from krrood.probabilistic_models.distributions.distributions import SymbolicDistribution
from krrood.probabilistic_models.distributions.multinomial import (
    MultinomialDistribution,
)
from krrood.probabilistic_models.exceptions import ShapeMismatchError
from krrood.probabilistic_models.probabilistic_circuit.relational.template import (
    RelationalDistributionTemplate,
)
from krrood.parametrization.feature_extraction.collection_association import (
    EmptyPosition,
)
from krrood.probabilistic_models.probabilistic_circuit.rx.probabilistic_circuit import (
    ProbabilisticCircuit,
    ProductUnit,
    SumUnit,
    Unit,
)
from krrood.probabilistic_models.probabilistic_circuit.tensorized.inner_layer.base import (
    Layer,
)
from krrood.probabilistic_models.probabilistic_circuit.tensorized.inner_layer.edge_matrix import (
    SparseEntries,
)
from krrood.probabilistic_models.probabilistic_circuit.tensorized.inner_layer.inner_layer_edge import (
    InnerLayerEdges,
)
from krrood.probabilistic_models.probabilistic_circuit.tensorized.inner_layer.product_layer import (
    ProductLayer,
)
from krrood.probabilistic_models.probabilistic_circuit.tensorized.inner_layer.sum_layer import (
    SumLayer,
)
from krrood.probabilistic_models.probabilistic_circuit.tensorized.input_layer.discrete_layer import (
    SymbolicLayer,
)
from krrood.probabilistic_models.probabilistic_circuit.tensorized.layered_probabilistic_circuit import (
    LayeredProbabilisticCircuit,
)
from krrood.random_events.variable import Symbolic

if TYPE_CHECKING:
    from krrood.entity_query_language.query.match import Match
    from krrood.probabilistic_models.probabilistic_circuit.relational.relational_probabilistic_circuit import (
        RelationalProbabilisticCircuit,
    )


@dataclass(kw_only=True)
class MarkovChainDistributionTemplate(RelationalDistributionTemplate):
    """
    A fitted distribution template for one sequential relation: one grounded circuit per
    position, chained into a hidden Markov model. The children of the root
    :class:`~krrood.probabilistic_models.probabilistic_circuit.rx.probabilistic_circuit.SumUnit` of each copy are the hidden states at that
    position, and ``root.subcircuits[s]`` is ``P(observation | state = s)``.
    """

    template_distribution: RelationalProbabilisticCircuit
    """
    The fitted :class:`RelationalProbabilisticCircuit` shared by every grounded part.
    """

    starting_distribution: SymbolicDistribution
    """
    Distribution over the chain's hidden state for the first grounded part. Its
    ``variable``'s domain enumerates the hidden states as ``0, 1, ..., K - 1``
    (``K`` = number of hidden states), the same indices ``root.subcircuits`` uses.
    """

    transition_model: MultinomialDistribution
    """
    Joint table over ``(state, next_state)`` pairs, row-stochastic given ``state``;
    applied between every consecutive pair of grounded parts.

    Both of its variables' domains must match :attr:`starting_distribution`'s.
    """

    def __post_init__(self):
        state_domain = self.starting_distribution.variable.domain
        transition_domains = tuple(
            variable.domain for variable in self.transition_model.variables
        )
        expected_domains = (state_domain, state_domain)
        if transition_domains != expected_domains:
            raise ShapeMismatchError(transition_domains, expected_domains)

    @property
    def _state_count(self) -> int:
        return len(self.starting_distribution.variable.domain.simple_sets)

    def _starting_probability(self, state: int) -> float:
        return self.starting_distribution.probabilities[hash(state)]

    def _transition_probability(self, state: int, next_state: int) -> float:
        return self.transition_model.probabilities[state, next_state]

    def ground(self, parts_to_ground: list[Match]) -> ProbabilisticCircuit:
        """
        Ground one copy of the template per part and chain them into a hidden Markov
        model.

        :param parts_to_ground: The query parts, one per position in the sequence, in
            sequence order.
        :return: A circuit over all variables implied by the query, with the per-
            position hidden states marginalized out. Empty if ``parts_to_ground`` is.
        """
        if len(parts_to_ground) == 0:
            return ProbabilisticCircuit()

        result = ProbabilisticCircuit()
        roots = [
            self._ground_and_mount_part(result, index, part)
            for index, part in enumerate(parts_to_ground)
        ]

        if len(roots[0].subcircuits) != self._state_count:
            raise ShapeMismatchError((len(roots[0].subcircuits),), (self._state_count,))

        # Read every position's emission branches once, up front, since the chain
        # built below mutates the circuit -- if it re-read a position's branches
        # after mutating an earlier one, "state s" could stop meaning the same thing
        # at every position.
        emission_given_state = [list(root.subcircuits) for root in roots]

        self._point_root_at_hidden_markov_chain(result, roots[0], emission_given_state)

        result.remove_unreachable_nodes(roots[0])
        result.simplify()
        return result

    @staticmethod
    def _ground_and_rename_part(
        template_distribution: RelationalProbabilisticCircuit,
        part: Match,
        index: int,
        excluded_variables: list,
    ) -> ProbabilisticCircuit:
        """
        Ground one part and rename its variables under its namespace prefix.

        :param template_distribution: The fitted circuit grounded once per part.
        :param part: The query part being grounded.
        :param index: Position of the part in its parent list; used as fallback prefix
            when ``part`` does not carry a symbolic variable.
        :param excluded_variables: Variables left unrenamed, e.g. latent variables
            shared with a parent circuit.
        :return: A self-contained circuit ready to be mounted into a parent circuit.
        """
        part_circuit = template_distribution.ground(part)
        prefix = MarkovChainDistributionTemplate._prefix_for_part(part, index)
        part_circuit.rename_variables_with_prefix(prefix, excluded_variables)
        return part_circuit

    @staticmethod
    def _mount_part(
        result: ProbabilisticCircuit, part_circuit: ProbabilisticCircuit
    ) -> Unit:
        """
        Mount an already-grounded, already-renamed part circuit into ``result``.

        :param result: The circuit ``part_circuit`` is mounted into.
        :param part_circuit: A self-contained circuit for one grounded part.
        :return: The root of the mounted part, owned by ``result``.
        """
        part_root_index = part_circuit.root.index
        node_index_map = result.mount(part_circuit.root)
        return node_index_map[part_root_index]

    def _ground_and_mount_part(
        self, result: ProbabilisticCircuit, index: int, part: Match
    ):
        """
        Ground one part of the sequence and mount it into ``result``.

        :param result: The circuit the grounded part is mounted into.
        :param index: Position of the part in the sequence; used as fallback prefix when
            ``part`` does not carry a symbolic variable.
        :param part: The query part being grounded.
        :return: The root of the mounted part, owned by ``result``.
        """
        part_circuit = self._ground_and_rename_part(
            self.template_distribution, part, index, []
        )
        return self._mount_part(result, part_circuit)

    def _point_root_at_hidden_markov_chain(
        self,
        result: ProbabilisticCircuit,
        first_root: SumUnit,
        emission_given_state: list,
    ) -> None:
        """
        Rebuild ``first_root``'s edges so it becomes the root of the whole chain, from the last
        position back to the first: each position pairs its emission with the sum of the next
        position's continuations, weighted by :attr:`transition_model`, and ``first_root``
        weights the whole continuations by :attr:`starting_distribution`.

        :param result: The circuit every new node is added to.
        :param first_root: The mounted root of the first grounded part; ends up as
            the root of the whole chain.
        :param emission_given_state: ``emission_given_state[t][s]`` is
            ``P(observation_t | state_t = s)``, read once before any mutation.
        """
        continuation_given_state = emission_given_state[-1]
        for position in reversed(range(len(emission_given_state) - 1)):
            continuation_given_state = self._continuation_given_state_at(
                result, position, continuation_given_state, emission_given_state
            )

        for state, own_subcircuit in enumerate(emission_given_state[0]):
            result.remove_edge(first_root, own_subcircuit)
            first_root.add_subcircuit(
                continuation_given_state[state],
                np.log(self._starting_probability(state)),
            )

    def _continuation_given_state_at(
        self,
        result: ProbabilisticCircuit,
        position: int,
        next_continuation_given_state: list,
        emission_given_state: list,
    ) -> list:
        """
        Build ``P(observation_position, ..., observation_{T-1} | state_position = s)``
        for every state ``s``, from the next position's already-built continuations.

        :param result: The circuit every new node is added to.
        :param position: The position this continuation is built for.
        :param next_continuation_given_state: Position ``position + 1``'s already-built
            continuations, indexed by state.
        :param emission_given_state: ``emission_given_state[t][s]`` is
            ``P(observation_t | state_t = s)``.
        :return: The new continuations for ``position``, indexed by state.
        """
        return [
            self._joint_of_emission_and_transition(
                result,
                position,
                state,
                next_continuation_given_state,
                emission_given_state,
            )
            for state in range(self._state_count)
        ]

    def _joint_of_emission_and_transition(
        self,
        result: ProbabilisticCircuit,
        position: int,
        state: int,
        next_continuation_given_state: list,
        emission_given_state: list,
    ) -> ProductUnit:
        """
        Build ``P(observation_position, ..., observation_{T-1} | state_position = state)``:
        the current position's own emission, paired with a sum over the next state of
        its continuation weighted by the transition probability.

        :param result: The circuit every new node is added to.
        :param position: The position this joint is built for.
        :param state: The state of ``position`` this joint is conditioned on.
        :param next_continuation_given_state: Position ``position + 1``'s already-built
            continuations, indexed by state.
        :param emission_given_state: ``emission_given_state[t][s]`` is
            ``P(observation_t | state_t = s)``.
        :return: The joint's root.
        """
        transition = SumUnit(probabilistic_circuit=result)
        for next_state in range(self._state_count):
            transition.add_subcircuit(
                next_continuation_given_state[next_state],
                np.log(self._transition_probability(state, next_state)),
            )
        joint = ProductUnit(probabilistic_circuit=result)
        joint.add_subcircuit(emission_given_state[position][state])
        joint.add_subcircuit(transition)
        return joint


# %% a chain over the classes of the parts of an ordered relation


@dataclass(kw_only=True)
class PartClassProbability:
    """
    The probability of one concrete class of parts at a point of a sequence of parts.
    """

    part_class: type
    """
    The concrete class of the part.
    """

    probability: float
    """
    The probability of the class at that point.
    """


@dataclass(kw_only=True)
class PartClassTransition:
    """
    The probability that a part of one concrete class directly follows a part of
    another.
    """

    predecessor_class: type
    """
    The class of the earlier part.
    """

    successor_class: type
    """
    The class of the part that follows it.
    """

    probability: float
    """
    The probability of the successor class given the predecessor class.
    """


@dataclass(kw_only=True)
class PartClassChain:
    """
    A Markov chain over the concrete classes of the parts of an ordered relation, with
    an end state, fitted on the orders of the training instances.

    It is queried as the circuit :meth:`to_circuit` translates it into.
    """

    empty_probability: float
    """
    The probability that the relation holds no part.
    """

    first_part_probabilities: list[PartClassProbability]
    """
    The probability of the class of the first part, for every class of the chain.
    """

    transitions: list[PartClassTransition]
    """
    The probability of the class of the next part given the class of a part, for every
    pair of classes of the chain.
    """

    last_part_probabilities: list[PartClassProbability]
    """
    The probability that a part of each class of the chain is the last one.
    """

    maximum_number_of_parts: int
    """
    The most parts any training instance held in the relation.
    """

    @classmethod
    def from_sequences(
        cls, *, sequences: list[list[type]], part_classes: Sequence[type]
    ) -> PartClassChain:
        """
        :param sequences: The class of every part of each training instance, in order.
        :param part_classes: The classes of the chain; every class in the sequences is
            one of them.
        :return: The chain of the highest likelihood of the sequences.
        """
        first_classes = Counter(sequence[0] for sequence in sequences if sequence)
        last_classes = Counter(sequence[-1] for sequence in sequences if sequence)
        pairs = Counter(
            (predecessor, successor)
            for sequence in sequences
            for predecessor, successor in zip(sequence, sequence[1:])
        )
        occurrences = Counter(
            part_class for sequence in sequences for part_class in sequence
        )
        non_empty = sum(first_classes.values())
        return cls(
            empty_probability=(len(sequences) - non_empty) / len(sequences),
            first_part_probabilities=[
                PartClassProbability(
                    part_class=part_class,
                    probability=first_classes[part_class] / len(sequences),
                )
                for part_class in part_classes
            ],
            transitions=[
                PartClassTransition(
                    predecessor_class=predecessor,
                    successor_class=successor,
                    probability=pairs[predecessor, successor]
                    / occurrences[predecessor],
                )
                for predecessor in part_classes
                for successor in part_classes
            ],
            last_part_probabilities=[
                PartClassProbability(
                    part_class=part_class,
                    probability=last_classes[part_class] / occurrences[part_class],
                )
                for part_class in part_classes
            ],
            maximum_number_of_parts=max(len(sequence) for sequence in sequences),
        )

    def to_circuit(
        self, *, positions: Sequence[Symbolic]
    ) -> LayeredProbabilisticCircuit:
        """
        :param positions: The variable of the class of the part at every position, at
            least one, in order, each with the classes of the chain and
            :attr:`~krrood.parametrization.feature_extraction.collection_association.EmptyPosition.PAST_THE_LAST_PART`
            as its values.
        :return: The distribution of the chain over the sequences of at most as many
            parts as there are positions, every position past the last part empty.
        """
        return PartClassChainCircuitBuilder(chain=self, positions=positions).build()


@dataclass(kw_only=True)
class PartClassChainCircuitBuilder:
    """
    Builds the layered circuit of a :class:`PartClassChain`, from the last position to
    the first: each position has the leaves of its values, the class of the part at it
    followed by the rest of the sequence, and the mixture of those given the class before.
    """

    chain: PartClassChain
    """
    The chain to translate.
    """

    positions: Sequence[Symbolic]
    """
    The variable of the class of the part at every position, in order.
    """

    @cached_property
    def variables(self) -> SortedSet[Symbolic]:
        """
        The variables of the circuit, in the order its layers refer to them.
        """
        return SortedSet(self.positions)

    @cached_property
    def part_classes(self) -> list[type]:
        """
        The classes of the chain, in the order of the rows and columns of its arrays.
        """
        return [
            first_part.part_class for first_part in self.chain.first_part_probabilities
        ]

    @cached_property
    def first_part_probabilities(self) -> npt.NDArray[np.float64]:
        """
        The probability of every class of the first part.
        """
        return np.array(
            [
                first_part.probability
                for first_part in self.chain.first_part_probabilities
            ]
        )

    @cached_property
    def transition_matrix(self) -> npt.NDArray[np.float64]:
        """
        The probability of the class of the next part, in a column, given the class of a
        part, in a row.
        """
        matrix = np.zeros((len(self.part_classes), len(self.part_classes)))
        for transition in self.chain.transitions:
            matrix[
                self.part_classes.index(transition.predecessor_class),
                self.part_classes.index(transition.successor_class),
            ] = transition.probability
        return matrix

    @cached_property
    def last_part_probabilities(self) -> npt.NDArray[np.float64]:
        """
        The probability that a part of every class is the last one.
        """
        probabilities = {
            last_part.part_class: last_part.probability
            for last_part in self.chain.last_part_probabilities
        }
        return np.array([probabilities[part_class] for part_class in self.part_classes])

    @cached_property
    def ending_probabilities(self) -> dict[int, npt.NDArray[np.float64]]:
        """
        The probability that the sequence ends within the positions from a position on,
        given every class of the part before it, keyed by every position after the first
        and by the number of positions.
        """
        result = {len(self.positions): self.last_part_probabilities}
        for position in reversed(range(1, len(self.positions))):
            result[position] = self.last_part_probabilities + (
                self.transition_matrix @ result[position + 1]
            )
        return result

    def build(self) -> LayeredProbabilisticCircuit:
        """
        :return: The circuit of the chain over :attr:`positions`.
        """
        rest = None
        continuations = None
        for position in reversed(range(len(self.positions))):
            continuations = self.continuation_layer(
                position=position, rest=rest, later_continuations=continuations
            )
            if position > 0:
                continued = self.ending_probabilities[position] > 0.0
                rest = self.mixture_layer(
                    position=position,
                    continuations=continuations,
                    next_class_probabilities=self.transition_matrix[continued],
                    ending_probabilities=self.last_part_probabilities[continued],
                )
        root = self.mixture_layer(
            position=0,
            continuations=continuations,
            next_class_probabilities=self.first_part_probabilities[np.newaxis],
            ending_probabilities=np.array([self.chain.empty_probability]),
        )
        return LayeredProbabilisticCircuit(self.variables, root)

    def continuing_classes(self, *, position: int) -> npt.NDArray[np.bool_]:
        """
        :param position: A position.
        :return: Whether the sequence can end within the positions after it, given every
            class of the part at it.
        """
        return self.ending_probabilities[position + 1] > 0.0

    def continuation_layer(
        self,
        *,
        position: int,
        rest: Layer | None,
        later_continuations: Layer | None,
    ) -> Layer:
        """
        :param position: A position.
        :param rest: The :meth:`mixture_layer` of the next position, ``None`` at the last.
        :param later_continuations: The continuation layer of the next position, ``None``
            at the last.
        :return: The layer with a node for every class the sequence can continue from,
            the part at the position of that class followed by the rest of the
            sequence, and a last node that leaves every position from it on empty.
        """
        values = [
            *itertools.compress(
                self.part_classes, self.continuing_classes(position=position)
            ),
            EmptyPosition.PAST_THE_LAST_PART,
        ]
        leaves = SymbolicLayer.from_distributions(
            variable_index=self.variables.index(self.positions[position]),
            distributions=[
                SymbolicDistribution(
                    variable=self.positions[position], probabilities={hash(value): 1.0}
                )
                for value in values
            ],
        )
        if rest is None:
            return leaves
        nodes = np.arange(len(values))
        return ProductLayer.from_edges(
            [leaves, rest, later_continuations],
            InnerLayerEdges(
                np.concatenate([nodes, nodes]),
                np.concatenate(
                    [np.zeros(len(values)), np.ones(len(values) - 1), [2]]
                ).astype(np.int64),
                np.concatenate(
                    [nodes, nodes[:-1], [later_continuations.number_of_nodes - 1]]
                ),
            ),
            len(values),
        )

    def mixture_layer(
        self,
        *,
        position: int,
        continuations: Layer,
        next_class_probabilities: npt.NDArray[np.float64],
        ending_probabilities: npt.NDArray[np.float64],
    ) -> SumLayer:
        """
        :param position: A position.
        :param continuations: The :meth:`continuation_layer` of the position.
        :param next_class_probabilities: The probability of every class of the part at
            the position, in a row for every node to build.
        :param ending_probabilities: The probability that the sequence ends before the
            position, for every node to build.
        :return: The layer of the distributions of the positions from the position on,
            given that the sequence ends within them; every node can end there.
        """
        continuing = self.continuing_classes(position=position)
        weights = np.column_stack(
            [
                next_class_probabilities[:, continuing]
                * self.ending_probabilities[position + 1][continuing],
                ending_probabilities,
            ]
        )
        weights = weights / weights.sum(axis=1, keepdims=True)
        rows, columns = np.nonzero(weights)
        return SumLayer.from_entries(
            [continuations],
            SparseEntries(np.log(weights[rows, columns]), rows, columns),
            len(weights),
        )
