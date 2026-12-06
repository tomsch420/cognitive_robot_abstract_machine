"""
A synthetic NAS-Bench-201 table, small enough for CI, in the layout of Syne Tune's
blackbox repository.
"""

from __future__ import annotations

import itertools
from pathlib import Path

import numpy as np
import pandas as pd
import pytest

from experiments.structure_campaigns.nasbench201.table import (
    CellOperationKind,
    NasBench201Dataset,
    NasBench201File,
    NasBench201Metric,
    NasBench201Table,
)

# %% a synthetic table


def synthetic_evaluations(
    *, operations: np.ndarray, number_of_seeds: int, number_of_epochs: int
) -> np.ndarray:
    """
    :param operations: The operation of every edge of every cell.
    :param number_of_seeds: How many training runs every cell has.
    :param number_of_epochs: How many epochs every run lasts.
    :return: Metrics in which 3x3 convolutions make a cell accurate and slow, and the
        seeds differ by a little noise.
    """
    convolutions_3x3 = (operations == CellOperationKind.CONVOLUTION_3X3).sum(axis=1)
    convolutions_1x1 = (operations == CellOperationKind.CONVOLUTION_1X1).sum(axis=1)
    epochs = np.arange(1, number_of_epochs + 1)
    final_accuracy = 0.3 + 0.1 * convolutions_3x3 + 0.03 * convolutions_1x1
    accuracy = final_accuracy[:, None, None] * np.sqrt(epochs / number_of_epochs)
    accuracy = accuracy + np.random.default_rng(0).normal(
        scale=0.005, size=(len(operations), number_of_seeds, number_of_epochs)
    )
    seconds_per_epoch = 10.0 + 10.0 * convolutions_3x3 + 3.0 * convolutions_1x1
    elapsed_time = np.broadcast_to(
        seconds_per_epoch[:, None, None] * epochs, accuracy.shape
    )
    evaluations = np.zeros((*accuracy.shape, len(NasBench201Metric)), dtype=np.float32)
    evaluations[..., NasBench201Metric.VALIDATION_ERROR] = 1.0 - accuracy
    evaluations[..., NasBench201Metric.TRAINING_ERROR] = 1.0 - accuracy
    evaluations[..., NasBench201Metric.EPOCH_RUNTIME] = seconds_per_epoch[:, None, None]
    evaluations[..., NasBench201Metric.ELAPSED_TIME] = elapsed_time
    return evaluations


@pytest.fixture(scope="session")
def synthetic_table() -> NasBench201Table:
    """
    Every cell trained for 20 epochs with two seeds.
    """
    operations = np.array(
        list(itertools.product([kind.value for kind in CellOperationKind], repeat=6))
    )
    return NasBench201Table(
        operations=operations,
        evaluations=synthetic_evaluations(
            operations=operations, number_of_seeds=2, number_of_epochs=20
        ),
    )


@pytest.fixture
def table_directory(tmp_path: Path, synthetic_table: NasBench201Table) -> Path:
    """
    The synthetic table as the files of Syne Tune's blackbox, its training runs on the
    second dataset and zeros on the others.
    """
    pd.DataFrame(
        synthetic_table.operations,
        columns=[f"hp_x{edge}" for edge in range(6)],
    ).to_parquet(tmp_path / NasBench201File.OPERATIONS)
    evaluations = np.zeros(
        (len(NasBench201Dataset), *synthetic_table.evaluations.shape), dtype=np.float32
    )
    evaluations[NasBench201Dataset.CIFAR100] = synthetic_table.evaluations
    np.save(tmp_path / NasBench201File.EVALUATIONS, evaluations)
    return tmp_path
