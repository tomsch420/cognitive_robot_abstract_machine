"""
Tests for building RAT-SPNs from training rows and fitting them on dataframes.
"""

from __future__ import annotations

import numpy as np
import pandas as pd
import pytest
from krrood.random_events.interval import closed, open_closed, singleton
from krrood.random_events.product_algebra import SimpleEvent
from krrood.random_events.variable import Continuous, Integer
from sortedcontainers import SortedSet

from krrood.probabilistic_models.learning.parameters.training_schedule import (
    Convergence,
)
from krrood.probabilistic_models.learning.structure.jpt.variables import (
    encoded_rows,
    infer_variables_from_dataframe,
)
from krrood.probabilistic_models.learning.structure.exceptions import NoRowsToFitError
from krrood.probabilistic_models.learning.structure.region_graph.exceptions import (
    IntegerVariableWithoutTrainingRowsError,
)
from krrood.probabilistic_models.learning.structure.region_graph.random_region_graph_learning import (
    RandomRegionGraphLearning,
)
from krrood.probabilistic_models.learning.structure.region_graph.region_graph import (
    RegionGraph,
)
from krrood.probabilistic_models.probabilistic_circuit.tensorized.input_layer.gaussian_layer import (
    GaussianLayer,
)
from krrood.probabilistic_models.probabilistic_circuit.tensorized.layered_probabilistic_circuit import (
    LayeredProbabilisticCircuit,
)

# %% building from training rows


@pytest.fixture(scope="module")
def counts_and_lengths() -> pd.DataFrame:
    """
    Rows of a count that takes the values one, two and four, and of a length that grows
    with it.
    """
    generator = np.random.default_rng(3)
    counts = generator.choice([1, 2, 4], size=200)
    return pd.DataFrame(
        {
            "count": counts,
            "length": 10.0 * counts + generator.normal(0.0, 1.0, size=200),
            "succeeded": counts > 1,
        }
    )


@pytest.fixture
def count_and_length_variables() -> SortedSet:
    """
    An integer count and a continuous length.
    """
    return SortedSet([Integer(name="count"), Continuous(name="length")])


def test_an_integer_variable_takes_only_the_values_of_its_training_rows(
    counts_and_lengths, count_and_length_variables
):
    rows = encoded_rows(data=counts_and_lengths, variables=count_and_length_variables)
    circuit = (
        RegionGraph(variables=count_and_length_variables, depth=1, repetitions=2)
        .create_random_region_graph()
        .to_probabilistic_circuit(input_units=3, sum_units=2, training_rows=rows)
    )
    [count] = [
        variable for variable in circuit.variables if isinstance(variable, Integer)
    ]
    possible = {
        value
        for value in range(6)
        if circuit.probability(
            event=SimpleEvent.from_data({count: singleton(value)}).as_composite_set()
        )
        > 0
    }
    assert possible == set(counts_and_lengths["count"])


def test_an_integer_variable_without_training_rows_is_refused(
    count_and_length_variables,
):
    region_graph = RegionGraph(
        variables=count_and_length_variables, depth=1, repetitions=2
    ).create_random_region_graph()
    with pytest.raises(IntegerVariableWithoutTrainingRowsError):
        region_graph.to_probabilistic_circuit(input_units=3, sum_units=2)


def test_the_initial_gaussians_are_centered_on_training_values(
    counts_and_lengths, count_and_length_variables
):
    rows = encoded_rows(data=counts_and_lengths, variables=count_and_length_variables)
    circuit = (
        RegionGraph(variables=count_and_length_variables, depth=1, repetitions=2)
        .create_random_region_graph()
        .to_probabilistic_circuit(input_units=3, sum_units=2, training_rows=rows)
    )
    locations = np.concatenate(
        [
            np.asarray(layer.location)
            for layer in circuit.root.all_layers()
            if isinstance(layer, GaussianLayer)
        ]
    )
    assert np.isin(locations, counts_and_lengths["length"].to_numpy()).all()


def test_missing_training_values_are_left_out_of_the_initial_gaussians(
    count_and_length_variables,
):
    rows = np.array([[1.0, 2.0], [2.0, np.nan], [1.0, 4.0]])
    circuit = (
        RegionGraph(variables=count_and_length_variables, depth=1, repetitions=2)
        .create_random_region_graph()
        .to_probabilistic_circuit(input_units=3, sum_units=2, training_rows=rows)
    )
    gaussians = [
        layer for layer in circuit.root.all_layers() if isinstance(layer, GaussianLayer)
    ]
    assert all(
        np.isin(np.asarray(layer.location), [2.0, 4.0]).all() for layer in gaussians
    )
    assert all(np.isfinite(np.asarray(layer.log_scale)).all() for layer in gaussians)


# %% encoding rows


def test_symbolic_values_are_encoded_as_the_positions_of_their_domain_elements(
    counts_and_lengths,
):
    variables = [
        annotated.variable
        for annotated in infer_variables_from_dataframe(counts_and_lengths)
    ]
    [succeeded] = [variable for variable in variables if variable.name == "succeeded"]
    rows = encoded_rows(data=counts_and_lengths, variables=[succeeded])
    assert set(rows[:, 0]) <= {
        float(position) for position in succeeded.domain.element_indices.values()
    }


# %% fitting on a dataframe


@pytest.fixture(scope="module")
def fitted_on_counts_and_lengths(counts_and_lengths) -> LayeredProbabilisticCircuit:
    """
    A RAT-SPN fitted on the counts and lengths.
    """
    return RandomRegionGraphLearning(
        depth=1, repetitions=2, convergence=Convergence(maximum_epochs=50)
    ).fit(data=counts_and_lengths)


def test_a_fitted_circuit_gives_no_probability_beyond_the_training_range(
    counts_and_lengths, fitted_on_counts_and_lengths
):
    rows, circuit = counts_and_lengths, fitted_on_counts_and_lengths
    [length] = [variable for variable in circuit.variables if variable.name == "length"]
    highest = float(rows["length"].max())
    beyond = SimpleEvent.from_data(
        {length: open_closed(highest, highest + 100.0)}
    ).as_composite_set()
    within = SimpleEvent.from_data(
        {length: closed(float(rows["length"].min()), highest)}
    ).as_composite_set()
    assert circuit.probability(event=beyond) == 0.0
    assert circuit.probability(event=within) == pytest.approx(1.0)


def test_fitting_makes_the_training_rows_more_likely(
    counts_and_lengths, fitted_on_counts_and_lengths
):
    rows, circuit = counts_and_lengths, fitted_on_counts_and_lengths
    untrained = RandomRegionGraphLearning(
        depth=1, repetitions=2, convergence=Convergence(maximum_epochs=1)
    ).fit(data=rows)
    assert np.mean(
        circuit.log_likelihood(
            events=encoded_rows(data=rows, variables=circuit.variables)
        )
    ) > np.mean(
        untrained.log_likelihood(
            events=encoded_rows(data=rows, variables=untrained.variables)
        )
    )


def test_fitting_on_no_rows_is_refused(counts_and_lengths):
    with pytest.raises(NoRowsToFitError):
        RandomRegionGraphLearning().fit(data=counts_and_lengths.iloc[:0])
