"""
Tests of Bayesian sum-product networks: the scopes are drawn from their exact posterior,
a state of the sampler and its circuit agree, and the averaged circuit fits its rows.
"""

from __future__ import annotations

# %% imports
import itertools
from collections import Counter
from datetime import timedelta

import numpy as np
import pytest
from krrood.random_events.set import Set
from krrood.random_events.variable import Continuous, Symbolic
from scipy.special import logsumexp
from sortedcontainers import SortedSet

from krrood.probabilistic_models.learning.structure.bayesian_sum_product_network.bayesian_sum_product_network import (
    BayesianSumProductNetwork,
    SamplingSchedule,
)
from krrood.probabilistic_models.learning.structure.bayesian_sum_product_network.input_models import (
    InputModels,
)
from krrood.probabilistic_models.learning.structure.bayesian_sum_product_network.region_tree import (
    UnitAssignment,
)
from krrood.probabilistic_models.learning.structure.training_rows import RowSample
from krrood.probabilistic_models.probabilistic_circuit.tensorized.layered_probabilistic_circuit import (
    LayeredProbabilisticCircuit,
)
from krrood.probabilistic_models.seed_sequence import ComparableSeedSequence

# %% fixtures


@pytest.fixture
def variables() -> SortedSet:
    """
    :return: Two continuous variables and two symbolic ones.
    """
    states = Set.from_iterable(iterable=["high", "low"])
    return SortedSet(
        [
            Continuous(name="a"),
            Continuous(name="b"),
            Symbolic(name="c", domain=states),
            Symbolic(name="d", domain=states),
        ]
    )


def clustered_rows(*, number_of_rows: int, seed: int) -> np.ndarray:
    """
    :param number_of_rows: The number of rows.
    :param seed: The seed of the draw.
    :return: Rows of two clusters that every variable depends on.
    """
    generator = np.random.default_rng(seed)
    cluster = generator.integers(0, 2, number_of_rows)
    flips = generator.random((number_of_rows, 2)) < 0.1
    return np.column_stack(
        [
            generator.normal(cluster * 6.0, 1.0),
            generator.normal(-cluster * 50.0, 5.0),
            cluster ^ flips[:, 0],
            cluster ^ flips[:, 1],
        ]
    )


@pytest.fixture
def short_schedule() -> SamplingSchedule:
    """
    :return: A few sweeps, three states of which are kept.
    """
    return SamplingSchedule(burn_in_sweeps=30, sampling_sweeps=30, number_of_samples=3)


# %% scopes


def test_the_scopes_are_drawn_from_their_posterior(variables):
    """
    For fixed latent variables, the assignments of all variables to the regions of a
    single partition are drawn as often as their prior times the marginal likelihoods of
    the assigned variables says.
    """
    data = clustered_rows(number_of_rows=6, seed=0)
    learning = BayesianSumProductNetwork(
        variables=variables,
        partitions_per_region=1,
        input_units=2,
        scope_concentration=1.0,
    )
    generator = np.random.default_rng(1)
    models = InputModels.from_data(variables=variables, data=data)
    root = learning.draw_prior_state(
        input_models=models, random_number_generator=generator
    )
    features = models.features(data=data)
    # the units of the regions split the rows differently, so the regions fit differently
    for region, units in zip(
        root.child_regions, (np.array([0, 0, 0, 1, 1, 1]), np.array([0, 1, 0, 1, 0, 1]))
    ):
        region.count_rows(
            assignment=UnitAssignment(rows=np.arange(6), units=units),
            features=features,
            random_number_generator=generator,
        )
    root.integrate_out_parameters()
    evidence = np.array(
        [region.log_marginal_likelihoods for region in root.child_regions]
    )
    assignments = list(itertools.product(range(2), repeat=len(variables)))

    def log_prior(assignment: tuple[int, ...]) -> float:
        """
        :return: The probability of the assignments drawn one after another from the
            shares of a Dirichlet distribution with concentration one.
        """
        counts, result = np.ones(2), 0.0
        for region in assignment:
            result += np.log(counts[region] / counts.sum())
            counts[region] += 1
        return result

    log_joint = np.array(
        [
            log_prior(assignment) + evidence[assignment, range(len(variables))].sum()
            for assignment in assignments
        ]
    )
    expected = np.exp(log_joint - logsumexp(log_joint))

    number_of_draws = 20_000
    drawn = Counter()
    for _ in range(number_of_draws):
        root.draw_scopes(random_number_generator=generator)
        drawn[tuple(root.child_regions[1].is_in_scope.astype(int))] += 1
    frequencies = [drawn[assignment] / number_of_draws for assignment in assignments]
    np.testing.assert_allclose(frequencies, expected, atol=0.02)


# %% states and circuits


@pytest.mark.parametrize("depth", [1, 2])
def test_a_state_and_its_circuit_have_the_same_likelihood(variables, depth):
    """
    The circuit of a state gives every row the likelihood the sampler evaluates, also
    when input regions have no variables, and is decomposable.
    """
    data = clustered_rows(number_of_rows=40, seed=2)
    models = InputModels.from_data(variables=variables, data=data)
    [gaussian, _] = models.models
    learning = BayesianSumProductNetwork(
        variables=variables,
        depth=depth,
        input_units=3,
        sum_units=2,
        regions_per_partition=3,
    )
    has_empty_region = False
    for seed in range(5):
        root = learning.draw_prior_state(
            input_models=models, random_number_generator=np.random.default_rng(seed)
        )
        root.evaluate(features=models.features(data=data))
        circuit = LayeredProbabilisticCircuit(variables=variables, root=root.to_layer())
        np.testing.assert_allclose(
            circuit.log_likelihood(events=data),
            root.log_likelihoods[:, 0] - np.log(gaussian.scales).sum(),
            rtol=1e-9,
        )
        assert circuit.is_decomposable()
        has_empty_region |= any(
            not region.is_in_scope.any() for region in root.child_regions
        )
    assert has_empty_region


# %% learning


def test_the_learned_circuit_beats_independent_variables(variables, short_schedule):
    """
    On unseen rows of two clusters the averaged circuit has a higher log-likelihood than
    the best product of independent distributions, one Gaussian or table per variable.
    """
    circuit = BayesianSumProductNetwork(
        variables=variables, input_units=4, schedule=short_schedule
    ).build_circuit(data=clustered_rows(number_of_rows=500, seed=3))
    unseen = clustered_rows(number_of_rows=500, seed=4)
    independent = -sum(
        0.5 * np.log(2 * np.pi * np.e * unseen[:, column].var()) for column in (0, 1)
    ) + sum(
        np.sum(share * np.log(share))
        for column in (2, 3)
        for share in [np.bincount(unseen[:, column].astype(int)) / len(unseen)]
    )
    assert circuit.log_likelihood(events=unseen).mean() > independent + 1.0


def test_the_circuit_mixes_the_kept_states(variables, short_schedule):
    """
    The root has one child for every kept state, all equally weighted.
    """
    circuit = BayesianSumProductNetwork(
        variables=variables, input_units=2, schedule=short_schedule
    ).build_circuit(data=clustered_rows(number_of_rows=50, seed=5))
    np.testing.assert_allclose(
        circuit.root.normalized_weights.reshape(-1),
        np.full(short_schedule.number_of_samples, 1 / short_schedule.number_of_samples),
    )


def test_the_same_seed_learns_the_same_circuit(variables, short_schedule):
    """
    Every draw comes from the seed sequence, that of the rows included.
    """
    data = clustered_rows(number_of_rows=60, seed=6)
    first, second, other = (
        BayesianSumProductNetwork(
            variables=variables,
            input_units=2,
            schedule=short_schedule,
            row_sample=RowSample(most_rows=40),
            seed_sequence=ComparableSeedSequence(entropy=(entropy,)),
        )
        .build_circuit(data=data)
        .log_likelihood(events=data)
        for entropy in (1, 1, 2)
    )
    np.testing.assert_array_equal(first, second)
    assert not np.allclose(first, other)


def test_rows_with_missing_values_are_learned_from(variables, short_schedule):
    """
    Half of the values missing, the circuit still finds the clusters: it fits unseen
    rows better than the circuit learned from rows whose columns are shuffled.
    """
    generator = np.random.default_rng(7)
    data = clustered_rows(number_of_rows=1000, seed=8)
    shuffled = np.column_stack([generator.permutation(column) for column in data.T])
    is_missing = generator.random(data.shape) < 0.5
    unseen = clustered_rows(number_of_rows=500, seed=9)

    def mean_log_likelihood(rows: np.ndarray) -> float:
        """
        :return: The mean log-likelihood of the unseen rows after learning from these.
        """
        circuit = BayesianSumProductNetwork(
            variables=variables, input_units=4, schedule=short_schedule
        ).build_circuit(data=np.where(is_missing, np.nan, rows))
        return circuit.log_likelihood(events=unseen).mean()

    assert mean_log_likelihood(data) > mean_log_likelihood(shuffled) + 0.5


# %% schedule


def test_a_time_limit_is_divided_like_the_sweeps():
    """
    Whichever of sweeps and time is further counts, and the burn-in takes its share of
    both.
    """
    schedule = SamplingSchedule(
        burn_in_sweeps=10, sampling_sweeps=30, maximum_duration=timedelta(seconds=40)
    )
    assert schedule.sampling_progress(
        sweeps=10, elapsed=timedelta(seconds=1)
    ) == pytest.approx(0.0)
    assert schedule.sampling_progress(
        sweeps=1, elapsed=timedelta(seconds=25)
    ) == pytest.approx(0.5)
    assert schedule.sampling_progress(
        sweeps=40, elapsed=timedelta(seconds=25)
    ) == pytest.approx(1.0)


def test_a_state_is_kept_even_if_one_sweep_takes_all_the_time(variables):
    """
    A time limit that has passed before the first sweep still gives a circuit.
    """
    schedule = SamplingSchedule(maximum_duration=timedelta(microseconds=1))
    data = clustered_rows(number_of_rows=20, seed=10)
    circuit = BayesianSumProductNetwork(
        variables=variables, input_units=2, schedule=schedule
    ).build_circuit(data=data)
    assert np.isfinite(circuit.log_likelihood(events=data)).all()
