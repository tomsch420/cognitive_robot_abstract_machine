"""
Comparing how quickly campaigns find sequences of primitives that do a manipulation
task.
"""

from __future__ import annotations

import dataclasses
from dataclasses import dataclass, field

from krrood.patterns.classproperty import classproperty

from experiments.structure_campaigns.evaluation import CampaignEvaluation
from experiments.structure_campaigns.robosuite_primitives.primitives import (
    PrimitiveKind,
)
from experiments.structure_campaigns.robosuite_primitives.trials import (
    FlatManipulation,
    FlatManipulationParameters,
    FlatManipulationPerformer,
    FlatManipulationSpace,
    Manipulation,
    ManipulationParametersWithSteps,
    ManipulationPerformer,
    ModelOfFlatManipulations,
    ModelOfManipulations,
    PrimitiveStructureSpace,
)

# %% the evaluation


@dataclass(kw_only=True)
class ManipulationEvaluation(CampaignEvaluation[Manipulation, FlatManipulation]):
    """
    Campaigns of manipulations; a successful trial scores higher the sooner it is done.
    """

    performer: ManipulationPerformer
    """
    Performs the manipulations and judges whether they succeed; every campaign gets a
    copy seeded by :attr:`seed`.
    """

    structure_space: PrimitiveStructureSpace = field(
        default_factory=PrimitiveStructureSpace
    )
    """
    Every sequence of up to five primitives within their bounds.
    """

    @classproperty
    def trial_model_type(cls) -> type[ModelOfManipulations]:
        return ModelOfManipulations

    @classproperty
    def flat_trial_model_type(cls) -> type[ModelOfFlatManipulations]:
        return ModelOfFlatManipulations

    @property
    def flat_space(self) -> FlatManipulationSpace:
        return FlatManipulationSpace(
            manipulation_space=self.structure_space.parameter_space,
            maximum_number_of_primitives=self.structure_space.maximum_number_of_steps,
        )

    def create_seeded_performer(self, *, seed: int) -> ManipulationPerformer:
        return dataclasses.replace(self.performer, seed=seed)

    def create_flat_performer(self, *, seed: int) -> FlatManipulationPerformer:
        return FlatManipulationPerformer(
            performer=self.create_seeded_performer(seed=seed),
            structure_space=self.structure_space,
        )

    def to_flat_parameters(
        self, *, parameters: ManipulationParametersWithSteps
    ) -> FlatManipulationParameters:
        return self.structure_space.to_flat_parameters(parameters=parameters)

    def structure_key(
        self, *, trial: Manipulation | FlatManipulation
    ) -> tuple[PrimitiveKind, ...]:
        if isinstance(trial, FlatManipulation):
            return trial.parameters.primitive_kinds
        return tuple(step.kind for step in trial.steps)

    def score(self, *, trial: Manipulation | FlatManipulation) -> float:
        return -trial.measurements.duration
