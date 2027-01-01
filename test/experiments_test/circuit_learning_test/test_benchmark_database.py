"""
Tests of the database that keeps every circuit, configuration and resource of the
benchmark.
"""

from __future__ import annotations

# %% imports
import dataclasses
import shutil
from datetime import timedelta
from pathlib import Path

import numpy as np
import pandas as pd
import pytest
from krrood_compute_resources.devices import Device
from krrood_compute_resources.machine import MachineShare

from experiments.circuit_learning.database import BenchmarkDatabase
from experiments.circuit_learning.datasets import BenchmarkDataset, DatasetName
from experiments.circuit_learning.limits import RunLimits
from experiments.circuit_learning.methods import (
    BenchmarkMethods,
    HiddenChowLiuTreeByExpectationMaximization,
    LearningMethod,
)
from experiments.circuit_learning.records import BenchmarkRun, RunKind, RunRecord
from experiments.circuit_learning.rows import TrainedCircuit
from experiments.experiment_definitions import RunStatus
from krrood.entity_query_language.factories import an, entity, variable
from krrood.probabilistic_models.learning.structure.cutset_network.cutset_network import (
    CutsetNetworkLearning,
)
from krrood.probabilistic_models.learning.structure.hidden_chow_liu_tree.hidden_chow_liu_tree import (
    HiddenChowLiuTree,
)
from krrood.probabilistic_models.probabilistic_circuit.tensorized.layered_probabilistic_circuit import (
    LayeredProbabilisticCircuit,
)


@pytest.fixture
def training_run() -> BenchmarkRun:
    """
    The training of the hidden Chow-Liu tree on NLTCS in its first setting.
    """
    return BenchmarkRun(
        kind=RunKind.TRAINING,
        dataset=DatasetName.NLTCS,
        method=LearningMethod.HIDDEN_CHOW_LIU_TREE,
        setting=BenchmarkMethods()
        .find(name=LearningMethod.HIDDEN_CHOW_LIU_TREE)
        .settings()[0],
    )


@pytest.fixture
def circuit(dataset) -> LayeredProbabilisticCircuit:
    """
    An untrained hidden Chow-Liu tree circuit of the dataset.
    """
    return HiddenChowLiuTree(
        variables=dataset.variables, hidden_states=3
    ).build_circuit(data=dataset.encoded(frame=dataset.train))


@pytest.fixture
def shared_layer_circuit() -> LayeredProbabilisticCircuit:
    """
    The circuit of a cutset network of eight symbolic columns drawn from two clusters,
    whose layers share child layers.
    """
    generator = np.random.default_rng(0)
    cluster = generator.integers(0, 2, 400)
    frame = pd.DataFrame(
        {
            f"x{index}": np.where(
                generator.random(400) < 0.2 + 0.6 * cluster, "high", "low"
            )
            for index in range(8)
        }
    )
    dataset = BenchmarkDataset(
        name=DatasetName.NLTCS, train=frame, validation=frame, test=frame
    )
    return (
        CutsetNetworkLearning(minimum_rows_to_split=20)
        .learn(variables=dataset.variables, data=dataset.encoded(frame=dataset.train))
        .to_circuit()
    )


@pytest.fixture(scope="module")
def empty_database_file(tmp_path_factory: pytest.TempPathFactory) -> Path:
    """
    :return: The file of an empty database, whose many tables are created only once.
    """
    path = tmp_path_factory.mktemp("empty") / "results.sqlite"
    return BenchmarkDatabase(path=path).path


@pytest.fixture
def database(tmp_path: Path, empty_database_file: Path) -> BenchmarkDatabase:
    """
    :return: An empty database.
    """
    return BenchmarkDatabase(
        path=Path(shutil.copy(empty_database_file, tmp_path / "results.sqlite"))
    )


# %% circuits


def test_every_training_run_is_given_its_own_circuit(
    database, training_run, circuit, shared_layer_circuit, dataset
):
    """
    Of the circuits of two runs that differ only in their seed, each run is given the
    one it learned, with the same likelihoods.
    """
    other_run = dataclasses.replace(training_run, seed=training_run.seed + 1)
    rows = dataset.encoded(frame=dataset.test)

    database.store(
        records=[
            TrainedCircuit(run=training_run, circuit=circuit),
            TrainedCircuit(run=other_run, circuit=shared_layer_circuit),
        ]
    )

    np.testing.assert_allclose(
        database.trained_circuit(training_run=training_run).log_likelihood(events=rows),
        circuit.log_likelihood(events=rows),
    )
    assert len(
        database.trained_circuit(training_run=other_run).root.all_layers()
    ) == len(shared_layer_circuit.root.all_layers())


def test_a_run_carried_out_again_is_given_its_last_circuit(
    database, training_run, circuit, shared_layer_circuit
):
    """
    A run that stored two circuits is given the later one.
    """
    for learned in (circuit, shared_layer_circuit):
        database.store(records=[TrainedCircuit(run=training_run, circuit=learned)])

    assert len(
        database.trained_circuit(training_run=training_run).root.all_layers()
    ) == len(shared_layer_circuit.root.all_layers())


# %% hyperparameters and resources


@pytest.mark.parametrize("name", list(LearningMethod))
def test_every_configuration_is_read_back_with_its_hyperparameters(
    database, training_run, name
):
    """
    The configured methods of the records equal those the runs learned with.
    """
    configurations = BenchmarkMethods().find(name=name).configurations()

    database.store(
        records=[
            RunRecord(
                run=training_run,
                status=RunStatus.FAILED,
                duration=timedelta(),
                configured_method=method,
            )
            for method in configurations
        ]
    )

    assert [
        record.configured_method for record in database.run_records()
    ] == configurations


def test_records_are_found_by_a_hyperparameter(database, training_run):
    """
    A query for a hyperparameter of a method finds the configurations that have it.
    """
    configurations = (
        BenchmarkMethods()
        .find(name=LearningMethod.HIDDEN_CHOW_LIU_TREE)
        .configurations()
    )
    database.store(records=configurations)
    hidden_states = configurations[0].hidden_states
    method = variable(HiddenChowLiuTreeByExpectationMaximization, domain=None)

    found = database.matching(
        query=an(entity(method).where(method.hidden_states == hidden_states))
    )

    assert found == [
        configuration
        for configuration in configurations
        if configuration.hidden_states == hidden_states
    ]


def test_records_are_found_by_the_resources_of_their_run(database, training_run):
    """
    A query for the memory of the share of a machine finds the runs that had it, with
    their share and limits.
    """
    records = [
        RunRecord(
            run=training_run,
            status=RunStatus.FINISHED,
            duration=timedelta(),
            share=MachineShare(
                device=Device.CENTRAL_PROCESSOR,
                processor_cores={0, 1},
                memory_budget_bytes=memory_budget_bytes,
                host_memory_limit_bytes=2**31,
            ),
            limits=RunLimits(memory_budget_bytes=memory_budget_bytes),
        )
        for memory_budget_bytes in (2**29, 2**30)
    ]
    database.store(records=records)
    record = variable(RunRecord, domain=None)

    found = database.matching(
        query=an(entity(record).where(record.share.memory_budget_bytes == 2**30))
    )

    assert found == records[1:]
