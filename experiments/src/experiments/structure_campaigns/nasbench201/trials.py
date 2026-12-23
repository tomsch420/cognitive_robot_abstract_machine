"""
Training a network built from a NAS-Bench-201 cell, as a trial whose steps are the
operations on the edges of the cell, in the order the table lists the edges.
"""

from __future__ import annotations

import math
from abc import ABC, abstractmethod
from dataclasses import dataclass, field

import numpy as np

from krrood.bounds import Bounds
from krrood.entity_query_language.factories import ConditionType
from krrood.entity_query_language.query.match import Match
from krrood.parametrization.trials.campaigns import TrialPerformer
from krrood.parametrization.trials.models import TrialModel
from krrood.parametrization.trials.parameter_spaces import ParameterSpace
from krrood.parametrization.trials.records import (
    Trial,
    TrialMeasurements,
    TrialParameters,
)
from krrood.parametrization.trials.steps import (
    ParametersWithSteps,
    TrialStep,
    TrialWithSteps,
)
from krrood.parametrization.trials.structure_campaigns import StructureSpace
from krrood.patterns.classproperty import classproperty

from experiments.structure_campaigns.nasbench201.table import (
    CellOperationKind,
    NasBench201Table,
)

# %% the operations on the edges of a cell


@dataclass(kw_only=True)
class CellOperation(TrialStep, ABC):
    """
    The operation on one edge of a cell; no operation has parameters of its own.
    """

    @classproperty
    @abstractmethod
    def operation_kind(cls) -> CellOperationKind:
        """
        The operation, as the table names it.
        """


@dataclass(kw_only=True)
class Zero(CellOperation):
    """
    An edge that passes nothing on.
    """

    @classproperty
    def operation_kind(cls) -> CellOperationKind:
        return CellOperationKind.ZERO


@dataclass(kw_only=True)
class SkipConnection(CellOperation):
    """
    An edge that passes its input on unchanged.
    """

    @classproperty
    def operation_kind(cls) -> CellOperationKind:
        return CellOperationKind.SKIP_CONNECTION


@dataclass(kw_only=True)
class Convolution1x1(CellOperation):
    """
    An edge that convolves its input with a 1x1 kernel.
    """

    @classproperty
    def operation_kind(cls) -> CellOperationKind:
        return CellOperationKind.CONVOLUTION_1X1


@dataclass(kw_only=True)
class Convolution3x3(CellOperation):
    """
    An edge that convolves its input with a 3x3 kernel.
    """

    @classproperty
    def operation_kind(cls) -> CellOperationKind:
        return CellOperationKind.CONVOLUTION_3X3


@dataclass(kw_only=True)
class AveragePooling3x3(CellOperation):
    """
    An edge that averages its input over 3x3 windows.
    """

    @classproperty
    def operation_kind(cls) -> CellOperationKind:
        return CellOperationKind.AVERAGE_POOLING_3X3


# %% what a training run varies by and measures


@dataclass(kw_only=True)
class TrainingParameters(TrialParameters):
    """
    How long a network is trained.
    """

    epochs: float
    """
    How many epochs it is trained for; the started epoch counts as a whole one.
    """


@dataclass(kw_only=True)
class TrainingMeasurements(TrialMeasurements):
    """
    How a network did once trained.
    """

    validation_accuracy: float
    """
    The share of the validation images it classifies correctly.
    """

    training_time: float
    """
    How long it was trained, in seconds.
    """


@dataclass(kw_only=True)
class CellTraining(
    TrialWithSteps[TrainingParameters, TrainingMeasurements, CellOperation]
):
    """
    One training run of a network, with the operations on the edges of its cell.
    """


@dataclass(kw_only=True)
class CellTrainingParameters(ParametersWithSteps[TrainingParameters, CellOperation]):
    """
    What a training run is tried with: the operations of the cell and how long to train.
    """


@dataclass(kw_only=True)
class ModelOfCellTrainings(TrialModel[CellTraining]):
    """
    What training runs, with the operations of each cell, tell about which succeed.
    """


# %% the cells and training runs a campaign may try


@dataclass(kw_only=True)
class TrainingSpace(ParameterSpace[TrainingParameters]):
    """
    How long a network may be trained.
    """

    epochs: Bounds[float] = field(
        default_factory=lambda: Bounds(lower=1.0, upper=200.0)
    )
    """
    The values of :attr:`TrainingParameters.epochs`.
    """

    def conditions(
        self, *, parameters: Match[TrainingParameters]
    ) -> list[ConditionType]:
        return self.conditions_within(value=parameters.epochs, bounds=self.epochs)


@dataclass(kw_only=True)
class CellStructureSpace(StructureSpace[CellTrainingParameters]):
    """
    Every cell, an operation on each of its six edges, trained for as long as
    :attr:`parameter_space` allows.
    """

    parameter_space: TrainingSpace = field(default_factory=TrainingSpace)
    """
    How long a network may be trained.
    """

    minimum_number_of_steps: int = 6
    """
    Every cell has an operation on each of its six edges.
    """

    maximum_number_of_steps: int = 6
    """
    Every cell has an operation on each of its six edges.
    """

    def step_conditions(self, *, step: Match[CellOperation]) -> list[ConditionType]:
        return []


# %% the operations as plain parameters


@dataclass(kw_only=True)
class FlatCellParameters(TrainingParameters):
    """
    The operations of a cell as one parameter per edge, named for the nodes the edge
    joins, beside how long the network is trained.
    """

    edge_0_to_1: CellOperationKind
    """
    The operation from the input node to the first inner node.
    """

    edge_0_to_2: CellOperationKind
    """
    The operation from the input node to the second inner node.
    """

    edge_1_to_2: CellOperationKind
    """
    The operation from the first to the second inner node.
    """

    edge_0_to_3: CellOperationKind
    """
    The operation from the input node to the output node.
    """

    edge_1_to_3: CellOperationKind
    """
    The operation from the first inner node to the output node.
    """

    edge_2_to_3: CellOperationKind
    """
    The operation from the second inner node to the output node.
    """

    @classmethod
    def from_cell_training_parameters(
        cls, *, parameters: CellTrainingParameters
    ) -> FlatCellParameters:
        """
        :param parameters: A cell, as steps, with how long to train it.
        :return: The same cell and training, as one parameter per edge.
        """
        (
            edge_0_to_1,
            edge_0_to_2,
            edge_1_to_2,
            edge_0_to_3,
            edge_1_to_3,
            edge_2_to_3,
        ) = (step.operation_kind for step in parameters.steps)
        return cls(
            epochs=parameters.trial_parameters.epochs,
            edge_0_to_1=edge_0_to_1,
            edge_0_to_2=edge_0_to_2,
            edge_1_to_2=edge_1_to_2,
            edge_0_to_3=edge_0_to_3,
            edge_1_to_3=edge_1_to_3,
            edge_2_to_3=edge_2_to_3,
        )

    @property
    def operations(self) -> tuple[CellOperationKind, ...]:
        """
        The operation of every edge, in the order the table lists the edges.
        """
        return (
            self.edge_0_to_1,
            self.edge_0_to_2,
            self.edge_1_to_2,
            self.edge_0_to_3,
            self.edge_1_to_3,
            self.edge_2_to_3,
        )


@dataclass(kw_only=True)
class FlatCellTraining(Trial[FlatCellParameters, TrainingMeasurements]):
    """
    One training run of a network, with the operations of its cell as parameters.
    """


@dataclass(kw_only=True)
class ModelOfFlatCellTrainings(TrialModel[FlatCellTraining]):
    """
    What training runs, with the operations of each cell as parameters, tell about which
    succeed.
    """


@dataclass(kw_only=True)
class FlatCellSpace(ParameterSpace[FlatCellParameters]):
    """
    Every cell, as one parameter per edge, trained for as long as :attr:`training_space`
    allows.
    """

    training_space: TrainingSpace = field(default_factory=TrainingSpace)
    """
    How long a network may be trained.
    """

    def conditions(
        self, *, parameters: Match[FlatCellParameters]
    ) -> list[ConditionType]:
        return self.training_space.conditions(parameters=parameters)


# %% training from the table


@dataclass(kw_only=True)
class TabulatedTraining(ABC):
    """
    Trains a network by reading its training run from the table, one of its seeds at
    random; the run succeeds when it is accurate enough in time.
    """

    table: NasBench201Table
    """
    The training runs.
    """

    accuracy_threshold: float = 0.85
    """
    The validation accuracy a successful run reaches at least.
    """

    training_time_budget: float = 2000.0
    """
    The longest a successful run trains, in seconds.
    """

    generator: np.random.Generator = field(default_factory=np.random.default_rng)
    """
    Chooses the seed of every run.
    """

    def measured(
        self, *, operations: tuple[CellOperationKind, ...], epochs: float
    ) -> TrainingMeasurements:
        """
        :param operations: The operation of every edge of the cell.
        :param epochs: How long to train.
        :return: How the network did, on a seed chosen at random.
        """
        evaluation = self.table.evaluation(
            operations=operations,
            seed=int(self.generator.integers(self.table.number_of_seeds)),
            epochs=min(max(math.ceil(epochs), 1), self.table.number_of_epochs),
        )
        return TrainingMeasurements(
            validation_accuracy=evaluation.validation_accuracy,
            training_time=evaluation.elapsed_time,
        )

    def succeeded(self, *, measurements: TrainingMeasurements) -> bool:
        """
        :param measurements: How a network did.
        :return: Whether it is accurate enough in time.
        """
        return (
            measurements.validation_accuracy >= self.accuracy_threshold
            and measurements.training_time <= self.training_time_budget
        )


@dataclass(kw_only=True)
class TabulatedCellTraining(
    TabulatedTraining, TrialPerformer[CellTrainingParameters, CellTraining]
):
    """
    Trains networks whose cells are given as steps.
    """

    def perform(self, *, parameters: CellTrainingParameters) -> CellTraining:
        measurements = self.measured(
            operations=tuple(step.operation_kind for step in parameters.steps),
            epochs=parameters.trial_parameters.epochs,
        )
        return CellTraining(
            parameters=parameters.trial_parameters,
            measurements=measurements,
            succeeded=self.succeeded(measurements=measurements),
            steps=parameters.steps,
        )


@dataclass(kw_only=True)
class TabulatedFlatCellTraining(
    TabulatedTraining, TrialPerformer[FlatCellParameters, FlatCellTraining]
):
    """
    Trains networks whose cells are given as parameters.
    """

    def perform(self, *, parameters: FlatCellParameters) -> FlatCellTraining:
        measurements = self.measured(
            operations=parameters.operations, epochs=parameters.epochs
        )
        return FlatCellTraining(
            parameters=parameters,
            measurements=measurements,
            succeeded=self.succeeded(measurements=measurements),
        )
