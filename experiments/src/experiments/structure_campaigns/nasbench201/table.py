"""
The tabulated training runs of NAS-Bench-201, as Syne Tune's blackbox repository stores
them: every cell trained for 200 epochs with three seeds on three datasets.
"""

from __future__ import annotations

import enum
from dataclasses import dataclass
from functools import cached_property
from pathlib import Path

import numpy as np
import pandas as pd

# %% what the table is about


class CellOperationKind(enum.StrEnum):
    """
    The operation on one edge of a cell, named as the table names it.
    """

    ZERO = "none"
    SKIP_CONNECTION = "skip_connect"
    CONVOLUTION_1X1 = "nor_conv_1x1"
    CONVOLUTION_3X3 = "nor_conv_3x3"
    AVERAGE_POOLING_3X3 = "avg_pool_3x3"


class NasBench201Dataset(enum.IntEnum):
    """
    The datasets the cells are trained on, by their position in the table.
    """

    CIFAR10 = 0
    CIFAR100 = 1
    IMAGENET16_120 = 2


class NasBench201Metric(enum.IntEnum):
    """
    What is recorded after every epoch, by its position in the table.
    """

    VALIDATION_ERROR = 0
    TRAINING_ERROR = 1
    EPOCH_RUNTIME = 2
    ELAPSED_TIME = 3


class NasBench201File(enum.StrEnum):
    """
    The files of the table in its directory.
    """

    OPERATIONS = "hyperparameters.parquet"
    EVALUATIONS = "objectives_evaluations.npy"


# %% one evaluation


@dataclass(kw_only=True)
class CellEvaluation:
    """
    How a cell did after some epochs of one training run.
    """

    validation_accuracy: float
    """
    The share of the validation images classified correctly.
    """

    elapsed_time: float
    """
    How long the training took up to then, in seconds.
    """


# %% the table


@dataclass(kw_only=True)
class NasBench201Table:
    """
    The training runs of every cell on one dataset.
    """

    operations: np.ndarray
    """
    The operation of every edge of every cell, one row per cell, as
    :class:`CellOperationKind` values.
    """

    evaluations: np.ndarray
    """
    The metrics of every cell, seed and epoch, indexed in that order, then by
    :class:`NasBench201Metric`.
    """

    @classmethod
    def from_directory(
        cls, *, directory: Path, dataset: NasBench201Dataset
    ) -> NasBench201Table:
        """
        :param directory: Where the files of Syne Tune's ``nasbench201`` blackbox are.
        :param dataset: The dataset whose training runs to read.
        :return: The table of that dataset.
        """
        operations = pd.read_parquet(directory / NasBench201File.OPERATIONS)
        evaluations = np.load(directory / NasBench201File.EVALUATIONS, mmap_mode="r")
        return cls(
            operations=operations.to_numpy(dtype=str),
            evaluations=np.asarray(evaluations[dataset]),
        )

    @property
    def number_of_seeds(self) -> int:
        """
        How many training runs every cell has.
        """
        return self.evaluations.shape[1]

    @property
    def number_of_epochs(self) -> int:
        """
        How many epochs every training run lasted.
        """
        return self.evaluations.shape[2]

    @cached_property
    def cell_indices(self) -> dict[tuple[CellOperationKind, ...], int]:
        """
        The row of every cell, by the operations of its edges.
        """
        return {
            tuple(CellOperationKind(operation) for operation in row): index
            for index, row in enumerate(self.operations)
        }

    def evaluation(
        self, *, operations: tuple[CellOperationKind, ...], seed: int, epochs: int
    ) -> CellEvaluation:
        """
        :param operations: The operation of every edge of the cell.
        :param seed: Which training run of the cell.
        :param epochs: After how many epochs, from one.
        :return: How the cell did after these epochs of that run.
        """
        metrics = self.evaluations[self.cell_indices[operations], seed, epochs - 1]
        return CellEvaluation(
            validation_accuracy=1.0
            - float(metrics[NasBench201Metric.VALIDATION_ERROR]),
            elapsed_time=float(metrics[NasBench201Metric.ELAPSED_TIME]),
        )
