"""
Chained copies of the circuits of consecutive parts as one layer graph: a hidden Markov
chain per point, built as a tree of latent variables whose states are the root
components of the circuit of every part.
"""

from __future__ import annotations

import copy
from dataclasses import dataclass

import numpy as np
from krrood.random_events.variable import Variable
from sortedcontainers import SortedSet

from krrood.probabilistic_models.learning.structure.hidden_chow_liu_tree.chow_liu_tree import (
    ChowLiuTree,
    ChowLiuTreeParameters,
)
from krrood.probabilistic_models.probabilistic_circuit.groundable_circuit import (
    ChainedCopies,
    ConditionedCopies,
)
from krrood.probabilistic_models.probabilistic_circuit.tensorized.array_types import (
    DenseEdgeValues,
)
from krrood.probabilistic_models.probabilistic_circuit.tensorized.inner_layer.base import (
    Layer,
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
from krrood.probabilistic_models.probabilistic_circuit.tensorized.point_conditioned_copies import (
    PointConditionedCopies,
)
from krrood.probabilistic_models.probabilistic_circuit.tensorized.stacked_copies import (
    StackedLayer,
)
from krrood.probabilistic_models.probabilistic_model import PartialPointType

# %% the states of a link


@dataclass(kw_only=True)
class StatesOfLink:
    """
    The states of one link of the chains, every state conditioned on the point of every
    chain.
    """

    states: list[StackedLayer]
    """
    Every state, node ``0`` of copy ``i`` the state conditioned on the ``i``-th point.
    """

    log_likelihoods: np.ndarray
    """
    The log-likelihood every state gives every point, shape (#points, #states).
    """

    def states_given_point(self, *, point_index: int) -> ProductLayer:
        """
        :param point_index: The index of a point.
        :return: The layer whose node ``k`` is state ``k`` conditioned on the point.
        """
        number_of_states = len(self.states)
        return ProductLayer.from_edges(
            child_layers=[state.layer for state in self.states],
            edges=InnerLayerEdges(
                nodes=np.arange(number_of_states),
                child_layer_indices=np.arange(number_of_states),
                child_nodes=np.concatenate(
                    [
                        state.nodes_of_copy(
                            copy=point_index, nodes=np.zeros(1, dtype=np.int64)
                        )
                        for state in self.states
                    ]
                ),
            ),
            number_of_nodes=number_of_states,
        )


# %% the parameters of the chains


@dataclass(kw_only=True)
class ChainParameters(ChowLiuTreeParameters):
    """
    The parameters of a forest of one chain per point, whose latent variable
    ``point_index * #links + link_index`` is a link of the chain of a point.

    Every state is weighed by the transition from the state before it and by the
    likelihood it gives the point, or by the transition alone if no state makes the
    point possible.
    """

    chain: ChainedCopies
    """
    The chained copies.
    """

    links: list[StatesOfLink]
    """
    The states of every link of the chain.
    """

    def input_layer(self, *, variable_index: int) -> Layer:
        point_index, link_index = divmod(variable_index, len(self.links))
        return self.links[link_index].states_given_point(point_index=point_index)

    def transition_weights(self, *, parent: int | None, child: int) -> DenseEdgeValues:
        point_index, link_index = divmod(child, len(self.links))
        prior = (
            self.chain.starting_log_probabilities[np.newaxis, :]
            if parent is None
            else self.chain.transition_log_probabilities[link_index - 1]
        )
        log_weights = (
            prior + self.links[link_index].log_likelihoods[point_index][np.newaxis, :]
        )
        log_weights = np.where(
            np.isfinite(log_weights).any(axis=1, keepdims=True), log_weights, prior
        )
        return np.exp(log_weights - log_weights.max(axis=1, keepdims=True))


# %% the chains


@dataclass(kw_only=True)
class LayeredChain:
    """
    Chained copies grounded as one layer graph, one chain per point.
    """

    chain: ChainedCopies
    """
    The chained copies.
    """

    points: list[PartialPointType]
    """
    The point every chain is conditioned on.
    """

    def root_layer(self, *, variables: SortedSet[Variable]) -> SumLayer:
        """
        :param variables: The variables of the circuit the chains are attached to.
        :return: The normalized layer whose node ``i`` is the chain of the ``i``-th
            point.
        """
        number_of_links = len(self.chain.links)
        latent_variables = np.arange(len(self.points) * number_of_links)
        tree = ChowLiuTree(
            parents=np.where(
                latent_variables % number_of_links == 0, -1, latent_variables - 1
            ),
            order=latent_variables,
        )
        conditioned_states: dict[
            tuple[int, tuple[Variable, ...]], list[PointConditionedCopies]
        ] = {}
        root = tree.build_layers(
            parameters=ChainParameters(
                chain=self.chain,
                links=[
                    self.states_of_link(
                        link=link,
                        variables=variables,
                        conditioned_states=conditioned_states,
                    )
                    for link in self.chain.links
                ],
            )
        )
        root.normalize()
        return root

    def states_of_link(
        self,
        *,
        link: ConditionedCopies,
        variables: SortedSet[Variable],
        conditioned_states: dict[
            tuple[int, tuple[Variable, ...]], list[PointConditionedCopies]
        ],
    ) -> StatesOfLink:
        """
        :param link: The copies of the circuit of one part.
        :param variables: The variables of the circuit the chains are attached to.
        :param conditioned_states: The states of every circuit and kept variables
            conditioned so far, which links of the same circuit share.
        :return: Every root component of the circuit of the part, or the circuit itself
            if its root does not mix, conditioned on every point and renamed.
        """
        key = (id(link.circuit), tuple(link.variables))
        if key not in conditioned_states:
            conditioned_states[key] = [
                PointConditionedCopies.from_points(
                    circuit=component, variables=link.variables, points=self.points
                )
                for component in link.circuit.root_mixture_components()
                or [link.circuit]
            ]
        remap = link.renamed_variable_indices(variables=variables)
        states = []
        for conditioned in conditioned_states[key]:
            layer = copy.deepcopy(conditioned.stacked.layer)
            layer.remap_variables(remap=remap)
            states.append(
                StackedLayer(
                    layer=layer,
                    nodes_per_copy=conditioned.stacked.nodes_per_copy,
                    is_shared=conditioned.stacked.is_shared,
                )
            )
        return StatesOfLink(
            states=states,
            log_likelihoods=np.stack(
                [
                    conditioned.log_likelihoods
                    for conditioned in conditioned_states[key]
                ],
                axis=1,
            ),
        )
