"""
The conjugate models of the input distributions of a Bayesian sum-product network, as
exponential families: the log-likelihood of a row is linear in features of the row, and
the summed features of the rows of a unit are all its posterior depends on.
"""

from __future__ import annotations

# %% imports
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from functools import cached_property

import numpy as np
import numpy.typing as npt
from krrood.random_events.variable import Continuous, Symbolic
from scipy.sparse import csr_array, hstack
from scipy.special import gammaln
from sortedcontainers import SortedSet
from typing_extensions import Self

from krrood.probabilistic_models.learning.structure.exceptions import (
    UnsupportedStructureVariableError,
)
from krrood.probabilistic_models.probabilistic_circuit.tensorized.array_types import (
    HostSampleArray,
    VariableIndices,
)
from krrood.probabilistic_models.probabilistic_circuit.tensorized.inner_layer.base import (
    Layer,
)
from krrood.probabilistic_models.probabilistic_circuit.tensorized.input_layer.discrete_layer import (
    SymbolicLayer,
)
from krrood.probabilistic_models.probabilistic_circuit.tensorized.input_layer.gaussian_layer import (
    GaussianLayer,
)
from krrood.probabilistic_models.probabilistic_circuit.tensorized.input_layer.probability_table import (
    DenseProbabilityTable,
)

# %% array types

UnitFeatures = npt.NDArray[np.float64]
"""
One value per input unit and feature: the summed features of the rows of every unit, or
the natural parameters its log-likelihood multiplies the features with.
"""

UnitVariableValues = npt.NDArray[np.float64]
"""
One value per input unit and variable.
"""

# %% input models


@dataclass(kw_only=True)
class InputModel(ABC):
    """
    The conjugate model of every variable of one kind, whose features are zero where a
    row misses the value of the variable.
    """

    columns: VariableIndices
    """
    The columns of the variables in the rows, in ascending order.
    """

    @property
    @abstractmethod
    def feature_columns(self) -> VariableIndices:
        """
        :return: The column of the variable every feature belongs to.
        """
        raise NotImplementedError

    @abstractmethod
    def features(self, *, data: HostSampleArray) -> csr_array:
        """
        :param data: The rows, not a number where a value is missing.
        :return: The features of every row.
        """
        raise NotImplementedError

    @abstractmethod
    def log_marginal_likelihoods(
        self, *, statistics: UnitFeatures
    ) -> UnitVariableValues:
        """
        :param statistics: The summed features of the rows of every unit.
        :return: The logarithm of the likelihood of the values of every variable in the
            rows of every unit, the parameters integrated out by their prior.
        """
        raise NotImplementedError

    @abstractmethod
    def draw_natural_parameters(
        self, *, statistics: UnitFeatures, random_number_generator: np.random.Generator
    ) -> UnitFeatures:
        """
        :param statistics: The summed features of the rows of every unit.
        :param random_number_generator: The source of the draw.
        :return: The natural parameters of every unit, drawn from their posterior.
        """
        raise NotImplementedError

    @abstractmethod
    def input_layer(self, *, column: int, natural_parameters: UnitFeatures) -> Layer:
        """
        :param column: The column of a variable of the model.
        :param natural_parameters: The natural parameters of every unit.
        :return: The input distribution of every unit over that variable.
        """
        raise NotImplementedError


@dataclass(kw_only=True)
class GaussianInputModel(InputModel):
    """
    Gaussians whose location and variance have a normal-inverse-gamma prior, centered on
    the mean and scaled by the standard deviation of the training rows.
    """

    centers: npt.NDArray[np.float64]
    """
    The mean of every variable in the training rows.
    """

    scales: npt.NDArray[np.float64]
    """
    The standard deviation of every variable in the training rows.
    """

    location_pseudo_count: float = 1.0
    """
    The number of rows the prior of the location counts as.
    """

    variance_shape: float = 2.0
    """
    The shape of the inverse gamma prior of the standardized variance.
    """

    variance_rate: float = 3.0
    """
    The rate of the inverse gamma prior of the standardized variance.
    """

    @classmethod
    def from_data(cls, *, columns: VariableIndices, data: HostSampleArray) -> Self:
        """
        :param columns: The columns of the continuous variables.
        :param data: The training rows, not a number where a value is missing.
        :return: The model centered and scaled by these rows; a constant variable keeps
            its scale.
        """
        values = data[:, columns]
        varies = np.nanmax(values, axis=0) > np.nanmin(values, axis=0)
        return cls(
            columns=columns,
            centers=np.nanmean(values, axis=0),
            scales=np.where(varies, np.nanstd(values, axis=0), 1.0),
        )

    @property
    def feature_columns(self) -> VariableIndices:
        return np.repeat(self.columns, 3)

    def features(self, *, data: HostSampleArray) -> csr_array:
        """
        One, the standardized value and its square for every variable.
        """
        values = (data[:, self.columns] - self.centers) / self.scales
        observed = ~np.isnan(values)
        values = np.where(observed, values, 0.0)
        return csr_array(
            np.stack([observed, values, values**2], axis=2).reshape(len(data), -1)
        )

    def posterior(self, *, statistics: UnitFeatures) -> NormalInverseGammaParameters:
        """
        :param statistics: The summed features of the rows of every unit.
        :return: The parameters of the posterior of every unit and variable.
        """
        counts, sums, squared_sums = np.moveaxis(
            statistics.reshape(len(statistics), -1, 3), 2, 0
        )
        pseudo_counts = self.location_pseudo_count + counts
        return NormalInverseGammaParameters(
            locations=sums / pseudo_counts,
            pseudo_counts=pseudo_counts,
            shapes=self.variance_shape + counts / 2,
            rates=self.variance_rate + (squared_sums - sums**2 / pseudo_counts) / 2,
        )

    def log_marginal_likelihoods(
        self, *, statistics: UnitFeatures
    ) -> UnitVariableValues:
        posterior = self.posterior(statistics=statistics)
        counts = posterior.pseudo_counts - self.location_pseudo_count
        return (
            gammaln(posterior.shapes)
            - gammaln(self.variance_shape)
            + self.variance_shape * np.log(self.variance_rate)
            - posterior.shapes * np.log(posterior.rates)
            + 0.5 * np.log(self.location_pseudo_count / posterior.pseudo_counts)
            - 0.5 * counts * np.log(2 * np.pi)
        )

    def draw_natural_parameters(
        self, *, statistics: UnitFeatures, random_number_generator: np.random.Generator
    ) -> UnitFeatures:
        posterior = self.posterior(statistics=statistics)
        precisions = (
            random_number_generator.standard_gamma(posterior.shapes) / posterior.rates
        )
        locations = random_number_generator.normal(
            posterior.locations, 1 / np.sqrt(posterior.pseudo_counts * precisions)
        )
        return np.stack(
            [
                0.5 * (np.log(precisions / (2 * np.pi)) - precisions * locations**2),
                precisions * locations,
                -0.5 * precisions,
            ],
            axis=2,
        ).reshape(len(statistics), -1)

    def input_layer(self, *, column: int, natural_parameters: UnitFeatures) -> Layer:
        position = int(np.searchsorted(self.columns, column))
        _, linear, quadratic = natural_parameters[
            :, 3 * position : 3 * (position + 1)
        ].T
        precisions = -2 * quadratic
        return GaussianLayer(
            node_variables=np.full(len(natural_parameters), column, dtype=np.int64),
            location=self.centers[position]
            + self.scales[position] * linear / precisions,
            log_scale=np.log(self.scales[position]) - 0.5 * np.log(precisions),
        )


@dataclass(kw_only=True)
class NormalInverseGammaParameters:
    """
    The parameters of a normal-inverse-gamma distribution for every unit and variable.
    """

    locations: UnitVariableValues
    """
    The mean of the location.
    """

    pseudo_counts: UnitVariableValues
    """
    The number of rows the location is known from.
    """

    shapes: UnitVariableValues
    """
    The shape of the inverse gamma distribution of the variance.
    """

    rates: UnitVariableValues
    """
    The rate of the inverse gamma distribution of the variance.
    """


@dataclass(kw_only=True)
class SymbolicInputModel(InputModel):
    """
    Categorical distributions whose probabilities have a symmetric Dirichlet prior.
    """

    numbers_of_states: npt.NDArray[np.int64]
    """
    The number of states of every variable.
    """

    concentration: float = 0.5
    """
    The concentration of the prior of every state.
    """

    @cached_property
    def first_features(self) -> npt.NDArray[np.int64]:
        """
        :return: The feature of the first state of every variable.
        """
        return np.concatenate([[0], np.cumsum(self.numbers_of_states)[:-1]])

    @property
    def feature_columns(self) -> VariableIndices:
        return np.repeat(self.columns, self.numbers_of_states)

    def features(self, *, data: HostSampleArray) -> csr_array:
        """
        One for the state of every variable, zero for its other states.
        """
        values = data[:, self.columns]
        rows, variables = np.nonzero(~np.isnan(values))
        return csr_array(
            (
                np.ones(len(rows)),
                (
                    rows,
                    self.first_features[variables]
                    + values[rows, variables].astype(np.int64),
                ),
            ),
            shape=(len(data), int(self.numbers_of_states.sum())),
        )

    def sums_over_states(self, *, values: UnitFeatures) -> UnitVariableValues:
        """
        :param values: One value per unit and state.
        :return: Their sum over the states of every variable.
        """
        return np.add.reduceat(values, self.first_features, axis=1)

    def log_marginal_likelihoods(
        self, *, statistics: UnitFeatures
    ) -> UnitVariableValues:
        total_concentrations = self.concentration * self.numbers_of_states
        return (
            gammaln(total_concentrations)
            - gammaln(total_concentrations + self.sums_over_states(values=statistics))
            + self.sums_over_states(
                values=gammaln(self.concentration + statistics)
                - gammaln(self.concentration)
            )
        )

    def draw_natural_parameters(
        self, *, statistics: UnitFeatures, random_number_generator: np.random.Generator
    ) -> UnitFeatures:
        # a draw of a small concentration can round to zero, whose logarithm is infinite
        masses = np.maximum(
            random_number_generator.standard_gamma(self.concentration + statistics),
            np.finfo(np.float64).tiny,
        )
        totals = self.sums_over_states(values=masses)
        return np.log(masses) - np.repeat(
            np.log(totals), self.numbers_of_states, axis=1
        )

    def input_layer(self, *, column: int, natural_parameters: UnitFeatures) -> Layer:
        position = int(np.searchsorted(self.columns, column))
        first = self.first_features[position]
        number_of_states = self.numbers_of_states[position]
        return SymbolicLayer(
            node_variables=np.full(len(natural_parameters), column, dtype=np.int64),
            states=np.arange(number_of_states),
            table=DenseProbabilityTable(
                log_probabilities=natural_parameters[
                    :, first : first + number_of_states
                ]
            ),
        )


# %% all variables


@dataclass(kw_only=True)
class InputModels:
    """
    The input models of all variables, their features side by side.
    """

    models: list[InputModel] = field(default_factory=list)
    """
    One model per kind of variable, together over every column.
    """

    @classmethod
    def from_data(cls, *, variables: SortedSet, data: HostSampleArray) -> Self:
        """
        :param variables: The variables, one per column of the rows.
        :param data: The training rows, not a number where a value is missing.
        :return: The models of the variables with their default priors.
        :raises UnsupportedStructureVariableError: If a variable is neither continuous
            nor symbolic.
        """
        unsupported = [
            variable
            for variable in variables
            if not isinstance(variable, (Continuous, Symbolic))
        ]
        if unsupported:
            raise UnsupportedStructureVariableError(variable=unsupported[0])
        is_continuous = np.array(
            [isinstance(variable, Continuous) for variable in variables]
        )
        continuous, symbolic = (
            np.flatnonzero(is_continuous),
            np.flatnonzero(~is_continuous),
        )
        result = cls()
        if len(continuous):
            result.models.append(
                GaussianInputModel.from_data(columns=continuous, data=data)
            )
        if len(symbolic):
            result.models.append(
                SymbolicInputModel(
                    columns=symbolic,
                    numbers_of_states=np.array(
                        [
                            len(variables[column].domain.simple_sets)
                            for column in symbolic
                        ]
                    ),
                )
            )
        return result

    @cached_property
    def feature_columns(self) -> VariableIndices:
        """
        :return: The column of the variable every feature belongs to.
        """
        return np.concatenate([model.feature_columns for model in self.models])

    @property
    def number_of_variables(self) -> int:
        """
        :return: The number of variables of all models.
        """
        return sum(len(model.columns) for model in self.models)

    def features(self, *, data: HostSampleArray) -> csr_array:
        """
        :param data: The rows, not a number where a value is missing.
        :return: The features of every row under every model.
        """
        return csr_array(
            hstack([model.features(data=data) for model in self.models], format="csr")
        )

    def split(self, *, values: UnitFeatures) -> list[UnitFeatures]:
        """
        :param values: One value per unit and feature.
        :return: The values of the features of every model.
        """
        ends = np.cumsum([len(model.feature_columns) for model in self.models])
        return np.split(values, ends[:-1], axis=1)

    def log_marginal_likelihoods(
        self, *, statistics: UnitFeatures
    ) -> UnitVariableValues:
        """
        :meth:`InputModel.log_marginal_likelihoods` of every model, one column per
        variable.
        """
        result = np.empty((len(statistics), self.number_of_variables))
        for model, own_statistics in zip(self.models, self.split(values=statistics)):
            result[:, model.columns] = model.log_marginal_likelihoods(
                statistics=own_statistics
            )
        return result

    def draw_natural_parameters(
        self, *, statistics: UnitFeatures, random_number_generator: np.random.Generator
    ) -> UnitFeatures:
        """
        :meth:`InputModel.draw_natural_parameters` of every model side by side.
        """
        return np.concatenate(
            [
                model.draw_natural_parameters(
                    statistics=own_statistics,
                    random_number_generator=random_number_generator,
                )
                for model, own_statistics in zip(
                    self.models, self.split(values=statistics)
                )
            ],
            axis=1,
        )

    def input_layers(
        self, *, is_in_scope: npt.NDArray[np.bool_], natural_parameters: UnitFeatures
    ) -> list[Layer]:
        """
        :param is_in_scope: Whether every variable is wanted.
        :param natural_parameters: The natural parameters of every unit.
        :return: The input distributions of the units over every wanted variable.
        """
        return [
            model.input_layer(column=int(column), natural_parameters=own_parameters)
            for model, own_parameters in zip(
                self.models, self.split(values=natural_parameters)
            )
            for column in model.columns[is_in_scope[model.columns]]
        ]
