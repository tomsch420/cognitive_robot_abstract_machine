"""
Chaining the parts of an ordered relation: each part is learned and grounded given the
part before it, so a relational circuit draws boards whose finishes alternate.
"""

from __future__ import annotations

import numpy as np
import pytest

from krrood.entity_query_language.factories import a
from krrood.probabilistic_models.learning.learning_method import LayeredLearning
from krrood.probabilistic_models.learning.parameters.training_schedule import (
    Convergence,
)
from krrood.probabilistic_models.learning.structure.jpt.jpt import JointProbabilityTree
from krrood.probabilistic_models.learning.structure.region_graph.random_region_graph_learning import (
    RandomRegionGraphLearning,
)
from krrood.probabilistic_models.probabilistic_circuit.relational.part_learning_methods import (
    PartLearningMethods,
)
from krrood.probabilistic_models.probabilistic_circuit.relational.relational_probabilistic_circuit import (
    RelationalProbabilisticCircuit,
)

from ..dataset.chained_parts import Board, Shelf, ShelfMaker

# %% fixtures


@pytest.fixture
def shelves() -> list[Shelf]:
    return ShelfMaker().shelves(count=60, seed=0)


@pytest.fixture
def chained_circuit(shelves) -> RelationalProbabilisticCircuit:
    return RelationalProbabilisticCircuit(chains_ordered_relations=True).fit(
        instances=shelves
    )


def share_of_neighbours_of_one_colour(
    *, circuit: RelationalProbabilisticCircuit, number_of_boards: int
) -> float:
    """
    :return: The share of neighbouring boards of the same finish among shelves of the
        number of boards drawn from the circuit.
    """
    query = a(Shelf)(boards=[a(Board)() for _ in range(number_of_boards)])
    query.resolve()
    np.random.seed(0)
    grounded = circuit.ground(query=query)
    colours = sorted(
        (
            variable
            for variable in grounded.variables
            if variable.name.endswith("colour")
        ),
        key=lambda variable: variable.name,
    )
    marginal = grounded.marginal(variables=colours)
    samples = marginal.sample(amount=200)[
        :, [marginal.variables.index(variable) for variable in colours]
    ]
    return float(np.mean(samples[:, 1:] == samples[:, :-1]))


# %% learning the chain


def test_a_circuit_fitted_without_chains_has_no_chain(shelves):
    circuit = RelationalProbabilisticCircuit().fit(instances=shelves)
    assert circuit.collection_distribution_templates["boards"].part_chain is None


def test_every_transition_of_a_chain_is_a_distribution(chained_circuit):
    chain = chained_circuit.collection_distribution_templates["boards"].part_chain
    assert chain.transitions
    for transition in chain.transitions:
        assert np.exp(transition.log_probabilities).sum(axis=1) == pytest.approx(1.0)


# %% grounding the chain


@pytest.fixture
def independent_share(shelves) -> float:
    return share_of_neighbours_of_one_colour(
        circuit=RelationalProbabilisticCircuit().fit(instances=shelves),
        number_of_boards=3,
    )


def test_boards_drawn_independently_repeat_their_neighbours_finish(independent_share):
    assert independent_share > 0.3


def test_chained_boards_repeat_their_neighbours_finish_far_less_often(
    chained_circuit, independent_share
):
    chained_share = share_of_neighbours_of_one_colour(
        circuit=chained_circuit, number_of_boards=3
    )
    assert chained_share < independent_share / 2


def test_a_grounded_chain_is_a_valid_circuit(chained_circuit):
    query = a(Shelf)(boards=[a(Board)(), a(Board)(), a(Board)()])
    query.resolve()
    assert chained_circuit.ground(query=query).is_valid()


# %% chains in layered circuits


@pytest.fixture
def layered_chained_circuit(shelves) -> RelationalProbabilisticCircuit:
    return RelationalProbabilisticCircuit(
        learning_method=LayeredLearning(method=JointProbabilityTree()),
        part_learning_methods=PartLearningMethods(
            default=LayeredLearning(method=JointProbabilityTree())
        ),
        chains_ordered_relations=True,
    ).fit(instances=shelves)


def test_chained_boards_of_a_layered_circuit_repeat_their_neighbours_finish_far_less_often(
    layered_chained_circuit, independent_share
):
    chained_share = share_of_neighbours_of_one_colour(
        circuit=layered_chained_circuit, number_of_boards=3
    )
    assert chained_share < independent_share / 2


def test_a_grounded_layered_chain_gives_its_boards_a_distribution(
    layered_chained_circuit,
):
    query = a(Shelf)(boards=[a(Board)(), a(Board)(), a(Board)()])
    query.resolve()
    grounded = layered_chained_circuit.ground(query=query)
    colours = [
        variable for variable in grounded.variables if variable.name.endswith("colour")
    ]
    marginal = grounded.marginal(variables=colours)
    assert len(colours) == 3
    assert np.exp(marginal.log_likelihood(events=marginal.sample(amount=50))).min() > 0


# %% chains of RAT-SPNs


def random_sum_product_network_circuit(
    *, chains_ordered_relations: bool
) -> RelationalProbabilisticCircuit:
    """
    :return: A relational circuit whose class and part circuits are RAT-SPNs.
    """
    method = RandomRegionGraphLearning(convergence=Convergence(maximum_epochs=30))
    return RelationalProbabilisticCircuit(
        learning_method=method,
        part_learning_methods=PartLearningMethods(default=method),
        chains_ordered_relations=chains_ordered_relations,
    )


def test_chained_boards_of_random_sum_product_networks_repeat_their_neighbours_finish_far_less_often(
    shelves,
):
    independent_share = share_of_neighbours_of_one_colour(
        circuit=random_sum_product_network_circuit(chains_ordered_relations=False).fit(
            instances=shelves
        ),
        number_of_boards=3,
    )
    chained_share = share_of_neighbours_of_one_colour(
        circuit=random_sum_product_network_circuit(chains_ordered_relations=True).fit(
            instances=shelves
        ),
        number_of_boards=3,
    )
    assert chained_share < independent_share / 2
