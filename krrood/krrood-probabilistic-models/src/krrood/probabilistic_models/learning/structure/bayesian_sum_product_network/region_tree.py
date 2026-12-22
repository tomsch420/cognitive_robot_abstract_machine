"""
The tree of regions and partitions a Bayesian sum-product network samples over: the
state of the Gibbs sampler of :cite:`trapp2019bayesian` and the draws that change it.
"""

from __future__ import annotations

# %% imports
from abc import ABC, abstractmethod
from dataclasses import dataclass, field

import numpy as np
import numpy.typing as npt
from scipy.sparse import csr_array
from scipy.special import logsumexp

from krrood.probabilistic_models.learning.structure.bayesian_sum_product_network.input_models import (
    InputModels,
    UnitFeatures,
)
from krrood.probabilistic_models.probabilistic_circuit.tensorized.inner_layer.base import (
    Layer,
)
from krrood.probabilistic_models.probabilistic_circuit.tensorized.inner_layer.edge_matrix import (
    DenseEdgeMatrix,
    SparseEntries,
)
from krrood.probabilistic_models.probabilistic_circuit.tensorized.inner_layer.product_layer import (
    ProductLayer,
)
from krrood.probabilistic_models.probabilistic_circuit.tensorized.inner_layer.sum_layer import (
    SumLayer,
)

# %% rows and their units


@dataclass(kw_only=True)
class UnitAssignment:
    """
    The units of a region or partition that some rows were drawn to pass through.
    """

    rows: npt.NDArray[np.int64]
    """
    The indices of the rows that reach the region or partition.
    """

    units: npt.NDArray[np.int64]
    """
    The unit every one of these rows passes through.
    """


# %% regions


@dataclass(kw_only=True)
class TreeRegion(ABC):
    """
    A region of the tree: units over the variables that the partitions above it
    currently assign to it, possibly none.
    """

    number_of_units: int
    """
    The number of units.
    """

    is_in_scope: npt.NDArray[np.bool_]
    """
    Whether every variable is assigned to the region.
    """

    log_likelihoods: npt.NDArray[np.float64] = field(init=False)
    """
    The log-likelihood of every row last evaluated under every unit.
    """

    @abstractmethod
    def evaluate(self, *, features: csr_array) -> None:
        """
        Compute :attr:`log_likelihoods` of this region and all regions below.

        :param features: The features of the rows.
        """
        raise NotImplementedError

    @abstractmethod
    def count_rows(
        self,
        *,
        assignment: UnitAssignment,
        features: csr_array,
        random_number_generator: np.random.Generator,
    ) -> None:
        """
        Draw the latent variables of the rows below their units and add the rows to the
        statistics of every unit they pass through.

        :param assignment: The rows that reach the region, of those last evaluated.
        :param features: The features of the rows last evaluated.
        :param random_number_generator: The source of the draw.
        """
        raise NotImplementedError

    @abstractmethod
    def clear_statistics(self) -> None:
        """
        Forget the rows counted in this region and all regions below.
        """
        raise NotImplementedError

    @abstractmethod
    def integrate_out_parameters(self) -> None:
        """
        Prepare the regions below for :meth:`draw_assignment_of_variable` once all rows
        are counted.
        """
        raise NotImplementedError

    @abstractmethod
    def draw_parameters(self, *, random_number_generator: np.random.Generator) -> None:
        """
        Draw the parameters of this region and all regions below from their posterior
        given the counted rows.

        :param random_number_generator: The source of the draw.
        """
        raise NotImplementedError

    @abstractmethod
    def remove_variable(self, *, column: int) -> None:
        """
        Take a variable out of the scope of this region and all regions below.

        :param column: The column of the variable.
        """
        raise NotImplementedError

    @abstractmethod
    def draw_assignment_of_variable(
        self, *, column: int, random_number_generator: np.random.Generator
    ) -> float:
        """
        Draw, for every partition below, the region a variable in no scope goes to if it
        reaches the partition, given the counted rows and the scopes of the others.

        :param column: The column of the variable.
        :param random_number_generator: The source of the draw.
        :return: The logarithm of the likelihood of the variable's values in the rows
            counted below, the assignments and the parameters integrated out.
        """
        raise NotImplementedError

    @abstractmethod
    def add_variable(self, *, column: int) -> None:
        """
        Put a variable into the scope of this region and of the regions below that the
        partitions last drew for it.

        :param column: The column of the variable.
        """
        raise NotImplementedError

    @abstractmethod
    def to_layer(self) -> Layer:
        """
        :return: The units with their current parameters, over the scope of the region,
            which is not empty.
        """
        raise NotImplementedError


@dataclass(kw_only=True)
class InputRegion(TreeRegion):
    """
    A region without partitions, whose units are products of one input distribution per
    variable of the scope.
    """

    input_models: InputModels
    """
    The models of the input distributions.
    """

    statistics: UnitFeatures = field(init=False)
    """
    The summed features of the rows counted in every unit.
    """

    natural_parameters: UnitFeatures = field(init=False)
    """
    The current parameters of every unit, for variables out of scope as well.
    """

    log_marginal_likelihoods: npt.NDArray[np.float64] = field(init=False)
    """
    For every variable, the logarithm of the likelihood of its values in the counted
    rows, the parameters of all units integrated out.
    """

    def __post_init__(self) -> None:
        """
        Start without counted rows.
        """
        self.clear_statistics()

    def evaluate(self, *, features: csr_array) -> None:
        in_scope = self.is_in_scope[self.input_models.feature_columns]
        self.log_likelihoods = features @ (self.natural_parameters * in_scope).T

    def count_rows(
        self,
        *,
        assignment: UnitAssignment,
        features: csr_array,
        random_number_generator: np.random.Generator,
    ) -> None:
        membership = csr_array(
            (np.ones(len(assignment.rows)), (assignment.units, assignment.rows)),
            shape=(self.number_of_units, features.shape[0]),
        )
        self.statistics += (membership @ features).toarray()

    def clear_statistics(self) -> None:
        self.statistics = np.zeros(
            (self.number_of_units, len(self.input_models.feature_columns))
        )

    def integrate_out_parameters(self) -> None:
        self.log_marginal_likelihoods = self.input_models.log_marginal_likelihoods(
            statistics=self.statistics
        ).sum(axis=0)

    def draw_parameters(self, *, random_number_generator: np.random.Generator) -> None:
        self.natural_parameters = self.input_models.draw_natural_parameters(
            statistics=self.statistics, random_number_generator=random_number_generator
        )

    def remove_variable(self, *, column: int) -> None:
        self.is_in_scope[column] = False

    def draw_assignment_of_variable(
        self, *, column: int, random_number_generator: np.random.Generator
    ) -> float:
        return float(self.log_marginal_likelihoods[column])

    def add_variable(self, *, column: int) -> None:
        self.is_in_scope[column] = True

    def to_layer(self) -> Layer:
        return ProductLayer.node_wise_product_or_only_child(
            child_layers=self.input_models.input_layers(
                is_in_scope=self.is_in_scope, natural_parameters=self.natural_parameters
            )
        )


@dataclass(kw_only=True)
class TreePartition:
    """
    A partition of the variables of a region among child regions, whose products are all
    combinations of one unit of every child region, in row-major order.
    """

    regions: list[TreeRegion]
    """
    The child regions.
    """

    concentration: float
    """
    The concentration of the Dirichlet prior of the share of variables of every region.
    """

    drawn_region: int = field(init=False)
    """
    The index of the region last drawn for a variable.
    """

    @property
    def units_of_regions(self) -> tuple[int, ...]:
        """
        :return: The number of units of every child region.
        """
        return tuple(region.number_of_units for region in self.regions)

    @property
    def number_of_products(self) -> int:
        """
        :return: The number of combinations of units of the child regions.
        """
        return int(np.prod(self.units_of_regions))

    def log_likelihoods(self) -> npt.NDArray[np.float64]:
        """
        :return: The log-likelihood of every row last evaluated under every product.
        """
        [result, *rest] = [region.log_likelihoods for region in self.regions]
        for log_likelihoods in rest:
            result = (
                result[:, :, np.newaxis] + log_likelihoods[:, np.newaxis]
            ).reshape(len(result), -1)
        return result

    def count_rows(
        self,
        *,
        assignment: UnitAssignment,
        features: csr_array,
        random_number_generator: np.random.Generator,
    ) -> None:
        """
        :meth:`TreeRegion.count_rows` of every child region, for rows assigned to
        products.
        """
        units_by_region = np.unravel_index(assignment.units, self.units_of_regions)
        for region, units in zip(self.regions, units_by_region):
            region.count_rows(
                assignment=UnitAssignment(rows=assignment.rows, units=units),
                features=features,
                random_number_generator=random_number_generator,
            )

    def draw_assignment_of_variable(
        self, *, column: int, random_number_generator: np.random.Generator
    ) -> float:
        """
        :meth:`TreeRegion.draw_assignment_of_variable` for this partition and those
        below.
        """
        variables_of_regions = np.array(
            [np.count_nonzero(region.is_in_scope) for region in self.regions]
        )
        prior = self.concentration + variables_of_regions
        log_joint = np.log(prior / prior.sum()) + [
            region.draw_assignment_of_variable(
                column=column, random_number_generator=random_number_generator
            )
            for region in self.regions
        ]
        self.drawn_region = int(
            np.argmax(log_joint + random_number_generator.gumbel(size=len(log_joint)))
        )
        return float(logsumexp(log_joint))

    def nonempty_regions(self) -> list[TreeRegion]:
        """
        :return: The child regions with variables.
        """
        return [region for region in self.regions if region.is_in_scope.any()]

    def to_layer(self) -> Layer:
        """
        :return: The products of the units of the child regions with variables.
        """
        layers = [region.to_layer() for region in self.nonempty_regions()]
        if len(layers) == 1:
            return layers[0]
        return ProductLayer.cross_product(child_layers=layers)

    def weights_of_nonempty_products(
        self, *, weights: npt.NDArray[np.float64]
    ) -> npt.NDArray[np.float64]:
        """
        :param weights: The weight of every product under every sum unit.
        :return: The weights of the nodes of :meth:`to_layer`, summed over the units of
            the regions without variables, which are all one.
        """
        empty_axes = tuple(
            axis + 1
            for axis, region in enumerate(self.regions)
            if not region.is_in_scope.any()
        )
        return (
            weights.reshape(len(weights), *self.units_of_regions)
            .sum(axis=empty_axes)
            .reshape(len(weights), -1)
        )


@dataclass(kw_only=True)
class MixtureRegion(TreeRegion):
    """
    A region whose sum units mix the products of all its partitions.
    """

    partitions: list[TreePartition]
    """
    The partitions of the region.
    """

    concentration: float
    """
    The concentration of the Dirichlet prior of the weights of every sum unit.
    """

    counts: npt.NDArray[np.float64] = field(init=False)
    """
    The number of counted rows of every sum unit that were drawn to every product.
    """

    weights: npt.NDArray[np.float64] = field(init=False)
    """
    The current weight of every product under every sum unit.
    """

    product_log_likelihoods: npt.NDArray[np.float64] = field(init=False)
    """
    The log-likelihood of every row last evaluated under every product.
    """

    def __post_init__(self) -> None:
        """
        Start without counted rows.
        """
        self.clear_statistics()

    @property
    def child_regions(self) -> list[TreeRegion]:
        """
        :return: The regions of all partitions.
        """
        return [region for partition in self.partitions for region in partition.regions]

    @property
    def first_products(self) -> npt.NDArray[np.int64]:
        """
        :return: The index of the first product of every partition, and the number of all
            products.
        """
        return np.cumsum(
            [0] + [partition.number_of_products for partition in self.partitions]
        )

    def evaluate(self, *, features: csr_array) -> None:
        for region in self.child_regions:
            region.evaluate(features=features)
        self.product_log_likelihoods = np.concatenate(
            [partition.log_likelihoods() for partition in self.partitions], axis=1
        )
        largest = self.product_log_likelihoods.max(axis=1, keepdims=True)
        self.log_likelihoods = largest + np.log(
            np.exp(self.product_log_likelihoods - largest) @ self.weights.T
        )

    def count_rows(
        self,
        *,
        assignment: UnitAssignment,
        features: csr_array,
        random_number_generator: np.random.Generator,
    ) -> None:
        products = self.draw_products(
            assignment=assignment, random_number_generator=random_number_generator
        )
        self.counts += np.bincount(
            assignment.units * self.counts.shape[1] + products,
            minlength=self.counts.size,
        ).reshape(self.counts.shape)
        first_products = self.first_products
        for partition, first, end in zip(
            self.partitions, first_products[:-1], first_products[1:]
        ):
            reaches = (products >= first) & (products < end)
            partition.count_rows(
                assignment=UnitAssignment(
                    rows=assignment.rows[reaches], units=products[reaches] - first
                ),
                features=features,
                random_number_generator=random_number_generator,
            )

    def draw_products(
        self,
        *,
        assignment: UnitAssignment,
        random_number_generator: np.random.Generator,
    ) -> npt.NDArray[np.int64]:
        """
        :param assignment: Rows and their sum units.
        :param random_number_generator: The source of the draw.
        :return: The product every row is drawn to from the posterior of the latent
            variable of its sum unit.
        """
        log_likelihoods = self.product_log_likelihoods[assignment.rows]
        joint = (
            np.exp(log_likelihoods - log_likelihoods.max(axis=1, keepdims=True))
            * self.weights[assignment.units]
        )
        cumulative = np.cumsum(joint, axis=1)
        thresholds = random_number_generator.random(len(joint)) * cumulative[:, -1]
        return np.argmax(cumulative > thresholds[:, np.newaxis], axis=1)

    def clear_statistics(self) -> None:
        self.counts = np.zeros((self.number_of_units, int(self.first_products[-1])))
        for region in self.child_regions:
            region.clear_statistics()

    def integrate_out_parameters(self) -> None:
        for region in self.child_regions:
            region.integrate_out_parameters()

    def draw_parameters(self, *, random_number_generator: np.random.Generator) -> None:
        masses = np.maximum(
            random_number_generator.standard_gamma(self.concentration + self.counts),
            np.finfo(np.float64).tiny,
        )
        self.weights = masses / masses.sum(axis=1, keepdims=True)
        for region in self.child_regions:
            region.draw_parameters(random_number_generator=random_number_generator)

    def remove_variable(self, *, column: int) -> None:
        self.is_in_scope[column] = False
        for region in self.child_regions:
            region.remove_variable(column=column)

    def draw_assignment_of_variable(
        self, *, column: int, random_number_generator: np.random.Generator
    ) -> float:
        return sum(
            partition.draw_assignment_of_variable(
                column=column, random_number_generator=random_number_generator
            )
            for partition in self.partitions
        )

    def add_variable(self, *, column: int) -> None:
        self.is_in_scope[column] = True
        for partition in self.partitions:
            partition.regions[partition.drawn_region].add_variable(column=column)

    def draw_scopes(self, *, random_number_generator: np.random.Generator) -> None:
        """
        Draw the regions of every variable in turn, in random order, from their
        posterior given the counted rows and the regions of the other variables.

        :param random_number_generator: The source of the draw.
        """
        self.integrate_out_parameters()
        for column in random_number_generator.permutation(len(self.is_in_scope)):
            self.remove_variable(column=column)
            self.draw_assignment_of_variable(
                column=column, random_number_generator=random_number_generator
            )
            self.add_variable(column=column)

    def to_layer(self) -> Layer:
        weights = np.concatenate(
            [
                partition.weights_of_nonempty_products(weights=own_weights)
                for partition, own_weights in zip(
                    self.partitions,
                    np.split(self.weights, self.first_products[1:-1], axis=1),
                )
            ],
            axis=1,
        )
        rows, columns = np.indices(weights.shape).reshape(2, -1)
        return SumLayer.from_entries(
            child_layers=[partition.to_layer() for partition in self.partitions],
            log_weights=SparseEntries(
                data=np.log(weights).reshape(-1), rows=rows, columns=columns
            ),
            number_of_nodes=self.number_of_units,
            edge_matrix_type=DenseEdgeMatrix,
        )
