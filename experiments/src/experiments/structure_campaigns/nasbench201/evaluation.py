"""
Comparing how quickly campaigns find cells that train accurately enough in time.
"""

from __future__ import annotations

import dataclasses
from dataclasses import dataclass, field

import numpy as np

from krrood.patterns.classproperty import classproperty

from experiments.structure_campaigns.evaluation import CampaignEvaluation
from experiments.structure_campaigns.nasbench201.table import CellOperationKind
from experiments.structure_campaigns.nasbench201.trials import (
    CellStructureSpace,
    CellTraining,
    CellTrainingParameters,
    FlatCellParameters,
    FlatCellSpace,
    FlatCellTraining,
    ModelOfCellTrainings,
    ModelOfFlatCellTrainings,
    TabulatedCellTraining,
    TabulatedFlatCellTraining,
)

# %% the evaluation


@dataclass(kw_only=True)
class NasBench201Evaluation(CampaignEvaluation[CellTraining, FlatCellTraining]):
    """
    Campaigns of training runs read from the NAS-Bench-201 table; a trial's score is its
    validation accuracy.
    """

    performer: TabulatedCellTraining
    """
    Trains the cells and judges whether they succeed; every campaign gets a copy whose
    seeds of the training runs are drawn from :attr:`seed`.
    """

    structure_space: CellStructureSpace = field(default_factory=CellStructureSpace)
    """
    Every cell, trained for as long as its parameter space allows.
    """

    @classproperty
    def trial_model_type(cls) -> type[ModelOfCellTrainings]:
        return ModelOfCellTrainings

    @classproperty
    def flat_trial_model_type(cls) -> type[ModelOfFlatCellTrainings]:
        return ModelOfFlatCellTrainings

    @property
    def flat_space(self) -> FlatCellSpace:
        return FlatCellSpace(training_space=self.structure_space.parameter_space)

    def create_seeded_performer(self, *, seed: int) -> TabulatedCellTraining:
        return dataclasses.replace(
            self.performer, generator=np.random.default_rng(seed)
        )

    def create_flat_performer(self, *, seed: int) -> TabulatedFlatCellTraining:
        return TabulatedFlatCellTraining(
            table=self.performer.table,
            accuracy_threshold=self.performer.accuracy_threshold,
            training_time_budget=self.performer.training_time_budget,
            generator=np.random.default_rng(seed),
        )

    def to_flat_parameters(
        self, *, parameters: CellTrainingParameters
    ) -> FlatCellParameters:
        return FlatCellParameters.from_cell_training_parameters(parameters=parameters)

    def structure_key(
        self, *, trial: CellTraining | FlatCellTraining
    ) -> tuple[CellOperationKind, ...]:
        if isinstance(trial, FlatCellTraining):
            return trial.parameters.operations
        return tuple(step.operation_kind for step in trial.steps)

    def score(self, *, trial: CellTraining | FlatCellTraining) -> float:
        return trial.measurements.validation_accuracy
