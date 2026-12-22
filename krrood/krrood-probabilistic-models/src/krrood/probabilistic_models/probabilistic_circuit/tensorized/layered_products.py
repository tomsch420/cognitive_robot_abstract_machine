"""
Products of conditioned copies of a circuit, stacked into one product layer.
"""

from __future__ import annotations

import copy
from dataclasses import dataclass

import numpy as np
from krrood.random_events.variable import Variable
from sortedcontainers import SortedSet

from krrood.probabilistic_models.distributions.helper import make_dirac
from krrood.probabilistic_models.probabilistic_circuit.groundable_circuit import (
    ProductsOfCopies,
)
from krrood.probabilistic_models.probabilistic_circuit.tensorized.array_types import (
    NodeIndices,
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
from krrood.probabilistic_models.probabilistic_circuit.tensorized.layered_chain import (
    LayeredChain,
)
from krrood.probabilistic_models.probabilistic_circuit.tensorized.point_conditioned_copies import (
    PointConditionedCopies,
)
from krrood.probabilistic_models.probabilistic_circuit.tensorized.stacked_copies import (
    StackedLayer,
)


@dataclass(kw_only=True)
class ProductFactor:
    """
    One child layer of a product layer, with the node every product multiplies.
    """

    layer: Layer
    """
    The child layer.
    """

    products: NodeIndices
    """
    The products that multiply a node of the child layer.
    """

    nodes: NodeIndices
    """
    The node of the child layer every one of ``products`` multiplies.
    """


@dataclass(kw_only=True)
class LayeredProducts:
    """
    Products of copies as one product layer, with node ``i`` the ``i``-th product.

    The conditioned copies of one circuit only differ in their weights, so they are
    stacked into one layer graph instead of being built one copy at a time.
    """

    products: ProductsOfCopies
    """
    The products.
    """

    @property
    def variables(self) -> SortedSet[Variable]:
        """
        :return: The variables of the products.
        """
        result = SortedSet(self.products.point_masses)
        for component in self.products.components:
            result.update(component.variables)
        for copies in self.products.conditioned_copies:
            result.update(copies.renaming[variable] for variable in copies.variables)
        for chain in self.products.chained_copies:
            for link in chain.links:
                result.update(link.renaming[variable] for variable in link.variables)
        return result

    @property
    def product_indices(self) -> NodeIndices:
        """
        :return: The index of every product.
        """
        return np.arange(len(self.products.points))

    def product_layer(self, *, variables: SortedSet[Variable]) -> ProductLayer:
        """
        :param variables: The variables of the circuit the layer is attached to.
        :return: The product layer.
        """
        factors = (
            self.conditioned_copy_factors(variables=variables)
            + self.point_mass_factors(variables=variables)
            + self.component_factors(variables=variables)
            + self.chain_factors(variables=variables)
        )
        edges = InnerLayerEdges(
            nodes=np.concatenate([factor.products for factor in factors]),
            child_layer_indices=np.concatenate(
                [
                    np.full(len(factor.products), factor_index, dtype=np.int64)
                    for factor_index, factor in enumerate(factors)
                ]
            ),
            child_nodes=np.concatenate([factor.nodes for factor in factors]),
        )
        return ProductLayer.from_edges(
            child_layers=[factor.layer for factor in factors],
            edges=edges,
            number_of_nodes=len(self.products.points),
        )

    def conditioned_copy_factors(
        self, *, variables: SortedSet[Variable]
    ) -> list[ProductFactor]:
        """
        :param variables: The variables of the circuit the layer is attached to.
        :return: A factor per conditioned copies, whose ``i``-th node is the root of
            the ``i``-th copy. Copies of the same circuit over the same variables are
            stacked once.
        """
        products = self.product_indices
        stacked_of_copies: dict[tuple[int, tuple[Variable, ...]], StackedLayer] = {}
        result = []
        for copies in self.products.conditioned_copies:
            key = (id(copies.circuit), tuple(copies.variables))
            if key not in stacked_of_copies:
                stacked_of_copies[key] = PointConditionedCopies.from_points(
                    circuit=copies.circuit,
                    variables=copies.variables,
                    points=self.products.points,
                ).stacked
            stacked = stacked_of_copies[key]
            layer = copy.deepcopy(stacked.layer)
            layer.remap_variables(
                remap=copies.renamed_variable_indices(variables=variables)
            )
            roots = stacked.nodes_of_copy(
                copy=products, nodes=np.zeros(len(products), dtype=np.int64)
            )
            result.append(ProductFactor(layer=layer, products=products, nodes=roots))
        return result

    def point_mass_factors(
        self, *, variables: SortedSet[Variable]
    ) -> list[ProductFactor]:
        """
        :param variables: The variables of the circuit the layer is attached to.
        :return: A factor per point mass variable, whose ``i``-th node is the point mass
            of the ``i``-th product.
        """
        # inline, since layered_probabilistic_circuit imports this module
        from krrood.probabilistic_models.probabilistic_circuit.tensorized.layered_probabilistic_circuit import (
            LayeredProbabilisticCircuit,
        )

        products = self.product_indices
        return [
            ProductFactor(
                layer=LayeredProbabilisticCircuit.point_masses_layer(
                    variable_index=variables.index(variable),
                    distributions=[make_dirac(variable, value) for value in values],
                ),
                products=products,
                nodes=products,
            )
            for variable, values in self.products.point_masses.items()
        ]

    def component_factors(
        self, *, variables: SortedSet[Variable]
    ) -> list[ProductFactor]:
        """
        :param variables: The variables of the circuit the layer is attached to.
        :return: A factor per component, multiplied only by its own product.
        """
        result = []
        for index, component in enumerate(self.products.components):
            component = copy.deepcopy(component)
            component.restore_variables(variables=variables)
            result.append(
                ProductFactor(
                    layer=component.root,
                    products=np.array([index]),
                    nodes=np.zeros(1, dtype=np.int64),
                )
            )
        return result

    def chain_factors(self, *, variables: SortedSet[Variable]) -> list[ProductFactor]:
        """
        :param variables: The variables of the circuit the layer is attached to.
        :return: A factor per chained copies, whose ``i``-th node is the chain of the
            ``i``-th product.
        """
        products = self.product_indices
        return [
            ProductFactor(
                layer=LayeredChain(chain=chain, points=self.products.points).root_layer(
                    variables=variables
                ),
                products=products,
                nodes=products,
            )
            for chain in self.products.chained_copies
        ]
