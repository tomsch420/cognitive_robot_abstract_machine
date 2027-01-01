"""
Tests of the requests of an agent that learned circuits answer, and of their
measurement.
"""

from __future__ import annotations

# %% imports
import gc
from collections.abc import Iterator
from datetime import timedelta
from pathlib import Path

import numpy as np
import pytest

from experiments.circuit_learning.datasets import BenchmarkDataset
from experiments.circuit_learning.database import BenchmarkDatabase
from experiments.circuit_learning.decision_cycle import (
    DatasetClass,
    DecisionCycleMeasurement,
    InstanceRequest,
    RequestGeneration,
)
from experiments.circuit_learning.methods import LearningMethod
from experiments.circuit_learning.rows import (
    AnsweredRequest,
    BenchmarkConfiguration,
    DecisionCycleCircuit,
)
from experiments.circuit_learning.settings import ComputationSetting
from krrood.probabilistic_models.probabilistic_circuit.tensorized.layered_probabilistic_circuit import (
    LayeredProbabilisticCircuit,
)
from krrood.probabilistic_models.seed_sequence import ComparableSeedSequence

# %% fixtures


@pytest.fixture(autouse=True)
def unfrozen_afterwards() -> Iterator[None]:
    """
    Garbage collection considers every object again after the test.
    """
    yield
    gc.unfreeze()


@pytest.fixture
def dataset_class(dataset: BenchmarkDataset) -> DatasetClass:
    """
    :return: The class of the rows of the dataset.
    """
    return DatasetClass(dataset=dataset)


@pytest.fixture
def measurement(
    dataset: BenchmarkDataset, tree_circuit: LayeredProbabilisticCircuit
) -> DecisionCycleMeasurement:
    """
    :return: The measurement of five requests to the joint probability tree.
    """
    return DecisionCycleMeasurement(
        dataset=dataset,
        configuration=BenchmarkConfiguration.from_setting(
            learning_method=LearningMethod.JOINT_PROBABILITY_TREE,
            dataset=dataset.name,
            setting=ComputationSetting.host(),
            seed_sequence=ComparableSeedSequence(entropy=(0,)),
        ),
        circuit=tree_circuit,
        number_of_requests=5,
        number_of_answers=10,
    )


def first_test_row_request(
    *, dataset_class: DatasetClass, columns: list[str]
) -> InstanceRequest:
    """
    :param dataset_class: The class of a dataset.
    :param columns: The columns that are given.
    :return: The request that gives these columns of the first test row.
    """
    return RequestGeneration(dataset_class=dataset_class).request_of_row(
        row=dataset_class.dataset.test.iloc[0].to_dict(), columns=columns
    )


# %% the class of a dataset


def test_a_circuit_over_the_attributes_gives_the_rows_the_same_likelihood(
    dataset: BenchmarkDataset,
    dataset_class: DatasetClass,
    tree_circuit: LayeredProbabilisticCircuit,
) -> None:
    """
    Renaming the variables keeps the order of the columns and of the symbolic values.
    """
    rows = dataset.encoded(frame=dataset.test)
    expected = tree_circuit.log_likelihood(events=rows)

    renamed = dataset_class.circuit_over_attributes(circuit=tree_circuit)

    np.testing.assert_array_equal(renamed.log_likelihood(events=rows), expected)
    assert list(renamed.variables) == dataset_class.variables_of_attributes()
    assert list(tree_circuit.variables) == list(dataset.variables)


def test_the_values_of_an_attribute_keep_the_positions_of_the_symbolic_values(
    dataset: BenchmarkDataset, dataset_class: DatasetClass
) -> None:
    """
    A position in the domain of an attribute stands for the same value as in the domain
    of its column.
    """
    for column, attribute in zip(
        dataset.variables, dataset_class.variables_of_attributes()
    ):
        if column.name not in dataset_class.value_types:
            continue
        assert [str(value) for value in attribute.domain.all_elements] == [
            str(value) for value in column.domain.all_elements
        ]


# %% requests


def test_the_answers_agree_with_what_the_request_gives(
    dataset: BenchmarkDataset,
    measurement: DecisionCycleMeasurement,
) -> None:
    """
    Every answer has the given symbolic value and lies in the given interval.
    """
    request = first_test_row_request(
        dataset_class=measurement.dataset_class, columns=["a", "c"]
    )
    [interval] = request.intervals
    names = measurement.dataset_class.attribute_names

    answers = [
        vars(answer)
        for answer in request.to_match().evaluate(backend=measurement.backend)
    ]

    assert len(answers) == measurement.number_of_answers
    assert {str(answer[names["c"]]) for answer in answers} == {
        dataset.test["c"].iloc[0]
    }
    assert all(
        interval.lower < answer[interval.attribute_name] < interval.upper
        for answer in answers
    )


def test_an_interval_is_one_standard_deviation_wide_around_the_value(
    dataset: BenchmarkDataset, dataset_class: DatasetClass
) -> None:
    """
    The interval of a continuous column is centered on the value of the row.
    """
    [interval] = first_test_row_request(
        dataset_class=dataset_class, columns=["a"]
    ).intervals

    assert interval.upper - interval.lower == pytest.approx(
        dataset.train["a"].std(ddof=0)
    )
    assert (interval.lower + interval.upper) / 2 == pytest.approx(
        dataset.test["a"].iloc[0]
    )


def test_requests_repeat_for_every_circuit_of_a_dataset(
    dataset: BenchmarkDataset,
) -> None:
    """
    Two generations with the same seed sequence give the same attributes of the same
    rows, half of the columns each.
    """
    [first, second] = [
        [
            (request.values, request.intervals)
            for request in RequestGeneration(
                dataset_class=DatasetClass(dataset=dataset)
            ).requests(number_of_requests=10)
        ]
        for _ in range(2)
    ]

    assert str(first) == str(second)
    assert {len(values) + len(intervals) for values, intervals in first} == {
        len(dataset.variables) // 2
    }


# %% measurement


def test_every_step_a_request_needs_is_measured(
    measurement: DecisionCycleMeasurement,
) -> None:
    """
    A request with a value and an interval goes through every step on a deterministic
    circuit, and one without an interval is not truncated.
    """
    [both, value_only] = [
        measurement.answered_request(
            request=first_test_row_request(
                dataset_class=measurement.dataset_class, columns=columns
            ),
            position=0,
            has_tractable_mode=True,
        )
        for columns in (["a", "c"], ["c"])
    ]

    assert None not in vars(both).values()
    assert value_only.truncation_duration is None
    assert value_only.number_of_units_after_truncation is None
    assert value_only.number_of_answers == measurement.number_of_answers


def test_a_request_without_probability_ends_at_the_step_that_finds_out(
    measurement: DecisionCycleMeasurement,
) -> None:
    """
    An interval outside of the support of the tree leaves no answer after truncation.
    """
    request = first_test_row_request(
        dataset_class=measurement.dataset_class, columns=["a"]
    )
    [interval] = request.intervals
    interval.lower, interval.upper = 1000.0, 1001.0

    result = measurement.answered_request(
        request=request, position=0, has_tractable_mode=True
    )

    assert result.truncation_duration is not None
    assert result.sampling_duration is None
    assert result.number_of_answers == 0


def test_the_circuit_is_measured_before_its_requests(
    measurement: DecisionCycleMeasurement,
) -> None:
    """
    The measurement gives one row for the circuit and then one per request.
    """
    [circuit, *requests] = measurement.run()

    assert type(circuit) is DecisionCycleCircuit
    assert circuit.has_tractable_mode
    assert circuit.number_of_units == measurement.circuit.number_of_nodes
    assert [request.position for request in requests] == list(
        range(measurement.number_of_requests)
    )


def test_no_request_starts_after_the_time_is_spent(
    measurement: DecisionCycleMeasurement,
) -> None:
    """
    Without time for the requests, only the circuit is measured.
    """
    measurement.maximum_duration = timedelta(seconds=-1)

    assert [type(row) for row in measurement.run()] == [DecisionCycleCircuit]


def test_the_measured_rows_are_stored(
    measurement: DecisionCycleMeasurement, tmp_path: Path
) -> None:
    """
    The rows read from the database equal the measured ones.
    """
    database = BenchmarkDatabase(path=tmp_path / "results.sqlite")
    [circuit, *requests] = measurement.run()

    database.store(records=[circuit, *requests])

    assert database.stored(record_type=DecisionCycleCircuit) == [circuit]
    assert database.stored(record_type=AnsweredRequest) == requests
