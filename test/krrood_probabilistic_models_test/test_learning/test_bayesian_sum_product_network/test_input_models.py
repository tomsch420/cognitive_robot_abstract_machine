"""
Tests of the conjugate input models: their marginal likelihoods are the products of the
posterior predictive densities of the rows, and their draws follow the posterior.
"""

from __future__ import annotations

# %% imports
import numpy as np
import pytest
import scipy.stats
from krrood.random_events.set import Set
from krrood.random_events.variable import Continuous, Integer, Symbolic
from sortedcontainers import SortedSet

from krrood.probabilistic_models.learning.structure.bayesian_sum_product_network.input_models import (
    GaussianInputModel,
    InputModels,
    SymbolicInputModel,
)
from krrood.probabilistic_models.learning.structure.exceptions import (
    UnsupportedStructureVariableError,
)

# %% fixtures


@pytest.fixture
def gaussian_data() -> np.ndarray:
    """
    :return: Rows of two continuous variables, the second missing in some rows.
    """
    data = np.random.default_rng(0).normal([3.0, -20.0], [0.5, 4.0], (12, 2))
    data[[2, 5], 1] = np.nan
    return data


@pytest.fixture
def gaussian_model(gaussian_data: np.ndarray) -> GaussianInputModel:
    """
    :return: The model of both continuous variables.
    """
    return GaussianInputModel.from_data(columns=np.arange(2), data=gaussian_data)


@pytest.fixture
def symbolic_model() -> SymbolicInputModel:
    """
    :return: The model of a variable of two and a variable of three states.
    """
    return SymbolicInputModel(columns=np.arange(2), numbers_of_states=np.array([2, 3]))


@pytest.fixture
def symbolic_data() -> np.ndarray:
    """
    :return: Rows of both symbolic variables, the first missing in one row.
    """
    return np.array([[0, 2], [1, 2], [np.nan, 0], [1, 1], [1, 2]], dtype=float)


# %% marginal likelihoods


def test_the_gaussian_marginal_likelihood_is_the_product_of_predictive_densities(
    gaussian_data, gaussian_model
):
    """
    Predicting every standardized value from the ones before it, by the Student's t
    distribution of the posterior predictive, gives the marginal likelihood.
    """
    features = gaussian_model.features(data=gaussian_data).toarray()
    expected = np.zeros(2)
    for column in range(2):
        values = gaussian_data[:, column]
        values = (values - np.nanmean(values)) / np.nanstd(values)
        for row in np.flatnonzero(~np.isnan(values)):
            posterior = gaussian_model.posterior(
                statistics=features[:row].sum(axis=0, keepdims=True)
            )
            pseudo_count = posterior.pseudo_counts[0, column]
            shape = posterior.shapes[0, column]
            expected[column] += scipy.stats.t.logpdf(
                values[row],
                df=2 * shape,
                loc=posterior.locations[0, column],
                scale=np.sqrt(
                    posterior.rates[0, column] * (1 + 1 / pseudo_count) / shape
                ),
            )
    np.testing.assert_allclose(
        gaussian_model.log_marginal_likelihoods(
            statistics=features.sum(axis=0, keepdims=True)
        )[0],
        expected,
        rtol=1e-10,
    )


def test_the_symbolic_marginal_likelihood_is_the_product_of_predictive_probabilities(
    symbolic_data, symbolic_model
):
    """
    Predicting every state from the counts of the ones before it gives the marginal
    likelihood.
    """
    expected = np.zeros(2)
    for column, number_of_states in enumerate(symbolic_model.numbers_of_states):
        counts = np.full(number_of_states, symbolic_model.concentration)
        for state in symbolic_data[~np.isnan(symbolic_data[:, column]), column]:
            expected[column] += np.log(counts[int(state)] / counts.sum())
            counts[int(state)] += 1
    statistics = (
        symbolic_model.features(data=symbolic_data).toarray().sum(axis=0, keepdims=True)
    )
    np.testing.assert_allclose(
        symbolic_model.log_marginal_likelihoods(statistics=statistics)[0],
        expected,
        rtol=1e-10,
    )


# %% draws


def test_the_likelihood_is_linear_in_the_features(gaussian_data, gaussian_model):
    """
    The features of a row times the natural parameters are the logarithmic density of
    its standardized values under the drawn input distributions, zero where missing.
    """
    parameters = gaussian_model.draw_natural_parameters(
        statistics=np.zeros((3, 6)), random_number_generator=np.random.default_rng(1)
    )
    features = gaussian_model.features(data=gaussian_data).toarray()
    for column in range(2):
        layer = gaussian_model.input_layer(column=column, natural_parameters=parameters)
        values = gaussian_data[:, column, np.newaxis]
        # the density of the standardized value is that of the value times the scale
        expected = scipy.stats.norm.logpdf(
            values, layer.location, np.exp(layer.log_scale)
        ) + np.log(gaussian_model.scales[column])
        own = slice(3 * column, 3 * (column + 1))
        np.testing.assert_allclose(
            features[:, own] @ parameters[:, own].T, np.nan_to_num(expected), rtol=1e-9
        )


def test_drawn_gaussians_center_on_many_rows(gaussian_model):
    """
    With many rows the posterior concentrates on their mean and standard deviation.
    """
    data = np.random.default_rng(2).normal([1.0, 5.0], [2.0, 0.3], (100_000, 2))
    model = GaussianInputModel.from_data(columns=np.arange(2), data=data)
    parameters = model.draw_natural_parameters(
        statistics=model.features(data=data).sum(axis=0).reshape(1, -1),
        random_number_generator=np.random.default_rng(3),
    )
    for column in range(2):
        layer = model.input_layer(column=column, natural_parameters=parameters)
        np.testing.assert_allclose(layer.location, data[:, column].mean(), atol=0.05)
        np.testing.assert_allclose(
            np.exp(layer.log_scale), data[:, column].std(), rtol=0.05
        )


def test_a_constant_variable_keeps_its_scale():
    """
    The scale of a constant variable is one, also where rounding makes its computed
    standard deviation positive.
    """
    data = np.full((1000, 1), 0.1)
    assert data.std() > 0
    model = GaussianInputModel.from_data(columns=np.arange(1), data=data)
    np.testing.assert_array_equal(model.scales, [1.0])


def test_the_mean_of_drawn_probabilities_is_the_posterior_mean(
    symbolic_data, symbolic_model
):
    """
    Averaged over many draws, the probability of every state is its count plus the
    concentration, normalized per variable.
    """
    statistics = (
        symbolic_model.features(data=symbolic_data).toarray().sum(axis=0, keepdims=True)
    )
    draws = np.exp(
        symbolic_model.draw_natural_parameters(
            statistics=np.repeat(statistics, 40_000, axis=0),
            random_number_generator=np.random.default_rng(4),
        )
    )
    masses = statistics + symbolic_model.concentration
    expected = masses / np.repeat(
        symbolic_model.sums_over_states(values=masses),
        symbolic_model.numbers_of_states,
        axis=1,
    )
    np.testing.assert_allclose(draws.mean(axis=0), expected[0], atol=0.01)


# %% variables


def test_a_variable_without_a_conjugate_model_is_refused():
    """
    Integer variables have no input model here.
    """
    variables = SortedSet([Integer(name="count")])
    with pytest.raises(UnsupportedStructureVariableError):
        InputModels.from_data(variables=variables, data=np.zeros((3, 1)))


def test_the_columns_of_mixed_variables_keep_their_order():
    """
    The marginal likelihoods of interleaved symbolic and continuous variables are in the
    order of the columns.
    """
    variables = SortedSet(
        [
            Symbolic(name="a", domain=Set.from_iterable(iterable=["x", "y"])),
            Continuous(name="b"),
            Symbolic(name="c", domain=Set.from_iterable(iterable=["x", "y", "z"])),
        ]
    )
    data = np.array([[0, 1.5, 2], [1, 0.5, 2], [1, 4.0, 0]], dtype=float)
    models = InputModels.from_data(variables=variables, data=data)
    result = models.log_marginal_likelihoods(
        statistics=models.features(data=data).sum(axis=0).reshape(1, -1)
    )[0]
    [gaussian, symbolic] = models.models
    np.testing.assert_allclose(
        result[[1]],
        gaussian.log_marginal_likelihoods(
            statistics=gaussian.features(data=data).sum(axis=0).reshape(1, -1)
        )[0],
    )
    np.testing.assert_allclose(
        result[[0, 2]],
        symbolic.log_marginal_likelihoods(
            statistics=symbolic.features(data=data).sum(axis=0).reshape(1, -1)
        )[0],
    )
