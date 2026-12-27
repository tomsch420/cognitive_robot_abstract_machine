"""
Circuits of trees of latent variables: every latent variable is a layer of units of its
variable, and every edge of the tree mixes the units of the child given every unit of
the parent.
"""

from __future__ import annotations

# %% imports
from abc import ABC, abstractmethod
from dataclasses import dataclass

import numpy as np
import numpy.typing as npt
from scipy.sparse import csr_array, sparray
from scipy.sparse.csgraph import (
    breadth_first_order,
    minimum_spanning_tree,
    shortest_path,
)

from krrood.probabilistic_models.probabilistic_circuit.tensorized.array_types import (
    DenseEdgeValues,
    VariableIndices,
)
from krrood.probabilistic_models.probabilistic_circuit.tensorized.inner_layer.base import (
    Layer,
)
from krrood.probabilistic_models.probabilistic_circuit.tensorized.inner_layer.edge_matrix import (
    BlockEdgeMatrix,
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


# %% parameters of a tree circuit


@dataclass(kw_only=True)
class ChowLiuTreeParameters(ABC):
    """
    The parameters of the circuit of a tree over variables: the units every variable
    contributes and the weights of the transitions from every unit of a parent to every
    unit of its child.
    """

    @abstractmethod
    def input_layer(self, *, variable_index: int) -> Layer:
        """
        :param variable_index: The index of a variable of the tree.
        :return: The units of the variable.
        """

    @abstractmethod
    def transition_weights(self, *, parent: int | None, child: int) -> DenseEdgeValues:
        """
        :param parent: The index of the parent variable, ``None`` for the root.
        :param child: The index of the child variable.
        :return: The unnormalized weight of every unit of the child given every unit of
            the parent, shape (#units of the parent or 1 for the root, #units of the
            child).
        """


# %% Chow-Liu tree


@dataclass(kw_only=True)
class ChowLiuTree:
    """
    The spanning tree over the variables that maximizes the summed pairwise mutual
    information, rooted at the first variable.
    """

    parents: VariableIndices
    """
    The parent of every variable, ``-1`` for the root.
    """

    order: VariableIndices
    """
    The variables in breadth-first order from the root, parents before children.
    """

    @classmethod
    def from_mutual_information(
        cls, *, mutual_information: npt.NDArray[np.float64]
    ) -> ChowLiuTree:
        """
        :param mutual_information: The symmetric matrix of pairwise mutual information.
        :return: The maximum spanning tree of the complete graph weighted by it.
        """
        # shift the weights to be positive, since the spanning tree reads zero as no edge
        costs = mutual_information.max() + 1.0 - mutual_information
        np.fill_diagonal(costs, 0.0)
        return cls.from_spanning_tree(
            spanning_tree=minimum_spanning_tree(costs), root=0
        )

    @classmethod
    def from_spanning_tree(cls, *, spanning_tree: sparray, root: int) -> ChowLiuTree:
        """
        :param spanning_tree: A spanning tree over the variables, read as undirected.
        :param root: The index of the variable to root the tree at.
        :return: The tree rooted at that variable.
        """
        order, predecessors = breadth_first_order(
            spanning_tree, i_start=root, directed=False, return_predecessors=True
        )
        parents = np.where(predecessors < 0, -1, predecessors)
        return cls(parents=parents.astype(np.int64), order=order.astype(np.int64))

    @property
    def edges(self) -> csr_array:
        """
        :return: The edges of the tree as an adjacency matrix, an entry from every
            child to its parent.
        """
        children = np.flatnonzero(self.parents >= 0)
        return csr_array(
            (np.ones(len(children)), (children, self.parents[children])),
            shape=(len(self.parents), len(self.parents)),
        )

    def rooted_at_centre(self) -> ChowLiuTree:
        """
        :return: The same tree rooted at its centre, the variable whose longest path to
            another variable is shortest; the lowest index among several.
        """
        distances = shortest_path(self.edges, directed=False, unweighted=True)
        return self.from_spanning_tree(
            spanning_tree=self.edges, root=int(np.argmin(distances.max(axis=1)))
        )

    def build_layers(self, *, parameters: ChowLiuTreeParameters) -> SumLayer:
        """
        :param parameters: The parameters of the circuit of the tree.
        :return: The root of the circuit of the tree: per variable and unit of its
            parent, a mixture over the variable's units, each multiplied by the mixtures
            of the variable's children given that unit. The variables of one depth
            share a product layer and a sum layer.
        """
        depths = np.zeros(len(self.parents), dtype=np.int64)
        for variable_index in self.order[1:].tolist():
            depths[variable_index] = depths[self.parents[variable_index]] + 1
        mixtures_below: SumLayer | None = None
        mixture_rows_below: dict[int, int] = {}
        for depth in range(int(depths.max()), -1, -1):
            level = [
                variable_index
                for variable_index in self.order.tolist()
                if depths[variable_index] == depth
            ]
            units, first_units = self.level_units(
                level=level,
                parameters=parameters,
                mixtures_below=mixtures_below,
                mixture_rows_below=mixture_rows_below,
            )
            mixtures_below, mixture_rows_below = self.level_mixtures(
                level=level,
                parameters=parameters,
                units=units,
                first_units=first_units,
            )
        return mixtures_below

    def level_units(
        self,
        *,
        level: list[int],
        parameters: ChowLiuTreeParameters,
        mixtures_below: SumLayer | None,
        mixture_rows_below: dict[int, int],
    ) -> tuple[ProductLayer, dict[int, int]]:
        """
        :param level: The variables of one depth.
        :param parameters: The parameters of the circuit of the tree.
        :param mixtures_below: The mixtures of the variables one depth below, ``None``
            at the deepest depth.
        :param mixture_rows_below: The first mixture of every variable one depth below.
        :return: The layer whose nodes are the units of the variables, each its input
            unit multiplied by the mixtures of the variable's children given it, and
            the first unit of every variable.
        """
        input_layers = [
            parameters.input_layer(variable_index=variable_index)
            for variable_index in level
        ]
        child_layers = input_layers + (
            [] if mixtures_below is None else [mixtures_below]
        )
        nodes, child_layer_indices, child_nodes = [], [], []
        first_units: dict[int, int] = {}
        first_unit = 0
        for position, (variable_index, input_layer) in enumerate(
            zip(level, input_layers)
        ):
            first_units[variable_index] = first_unit
            units = first_unit + np.arange(input_layer.number_of_nodes)
            nodes.append(units)
            child_layer_indices.append(np.full(len(units), position))
            child_nodes.append(np.arange(len(units)))
            for child in np.flatnonzero(self.parents == variable_index).tolist():
                nodes.append(units)
                child_layer_indices.append(np.full(len(units), len(input_layers)))
                child_nodes.append(mixture_rows_below[child] + np.arange(len(units)))
            first_unit += len(units)
        return (
            ProductLayer.from_edges(
                child_layers=child_layers,
                edges=InnerLayerEdges(
                    nodes=np.concatenate(nodes),
                    child_layer_indices=np.concatenate(child_layer_indices),
                    child_nodes=np.concatenate(child_nodes),
                ),
                number_of_nodes=first_unit,
            ),
            first_units,
        )

    def level_mixtures(
        self,
        *,
        level: list[int],
        parameters: ChowLiuTreeParameters,
        units: ProductLayer,
        first_units: dict[int, int],
    ) -> tuple[SumLayer, dict[int, int]]:
        """
        :param level: The variables of one depth.
        :param parameters: The parameters of the circuit of the tree.
        :param units: The units of the variables.
        :param first_units: The first unit of every variable.
        :return: The layer whose nodes are, per variable and unit of its parent, the
            mixture over the variable's units weighted by the transitions, and the first
            mixture of every variable.
        """
        rows, columns, log_weights = [], [], []
        first_rows: dict[int, int] = {}
        first_row = 0
        for variable_index in level:
            parent = int(self.parents[variable_index])
            weights = parameters.transition_weights(
                parent=None if parent < 0 else parent, child=variable_index
            )
            weight_rows, weight_columns = np.nonzero(np.ones_like(weights))
            first_rows[variable_index] = first_row
            rows.append(first_row + weight_rows)
            columns.append(first_units[variable_index] + weight_columns)
            log_weights.append(np.log(weights[weight_rows, weight_columns]))
            first_row += weights.shape[0]
        return (
            SumLayer.from_entries(
                child_layers=[units],
                log_weights=SparseEntries(
                    data=np.concatenate(log_weights),
                    rows=np.concatenate(rows),
                    columns=np.concatenate(columns),
                ),
                number_of_nodes=first_row,
                edge_matrix_type=BlockEdgeMatrix,
            ),
            first_rows,
        )
