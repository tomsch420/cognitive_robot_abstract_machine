"""
Comparing how quickly campaigns find trials that succeed, round after round, each round
learning from the trials of every earlier one, on any benchmark whose trials have steps.
"""

from __future__ import annotations

import enum
import time
from abc import ABC, abstractmethod
from collections.abc import Hashable
from dataclasses import dataclass, field

import numpy as np
from typing_extensions import Generic, TypeVar

from krrood.parametrization.trials.campaigns import TrialPerformer
from krrood.parametrization.trials.models import TrialModel
from krrood.parametrization.trials.parameter_spaces import ParameterSpace
from krrood.parametrization.trials.records import Trial, TrialParameters
from krrood.parametrization.trials.steps import ParametersWithSteps, TrialWithSteps
from krrood.parametrization.trials.structure_campaigns import (
    StructureSpace,
    StructureThenParameters,
)
from krrood.patterns.classproperty import classproperty
from krrood.patterns.subclass_safe_generic import SubClassSafeGeneric
from krrood.probabilistic_models.learning.learning_method import (
    LayeredLearning,
    LearningMethod,
)
from krrood.probabilistic_models.learning.parameters.training_schedule import (
    Convergence,
)
from krrood.probabilistic_models.learning.structure.jpt.jpt import JointProbabilityTree
from krrood.probabilistic_models.learning.structure.region_graph.random_region_graph_learning import (
    RandomRegionGraphLearning,
)
from krrood.probabilistic_models.probabilistic_circuit.relational.part_learning_methods import (
    PartLearningMethods,
)

# %% what is compared


class CampaignMethod(enum.StrEnum):
    """
    How a campaign chooses the trials of its next round.
    """

    STRUCTURE_FROM_JOINT_PROBABILITY_TREES = "structure, then parameters (JPT)"
    """
    The structure, then its parameters, drawn from folded joint probability trees of the
    successful trials.
    """

    STRUCTURE_FROM_RANDOM_SUM_PRODUCT_NETWORKS = "structure, then parameters (RAT-SPN)"
    """
    The structure, then its parameters, drawn from RAT-SPNs of the successful trials.
    """

    EXPLORING_ONLY = "exploring only"
    """
    Every structure and its parameters drawn uniformly.
    """

    FLAT_NEAR_SUCCESSES = "flat, near successes"
    """
    The structure as plain parameters, drawn from kernels on the successful trials.
    """

    FLAT_FROM_JOINT_PROBABILITY_TREES = "flat (JPT)"
    """
    The structure as plain parameters, drawn from folded joint probability trees of the
    successful trials.
    """

    @property
    def is_flat(self) -> bool:
        """
        Whether the method takes the structure as plain parameters.
        """
        return self in (
            CampaignMethod.FLAT_NEAR_SUCCESSES,
            CampaignMethod.FLAT_FROM_JOINT_PROBABILITY_TREES,
        )


@dataclass(kw_only=True)
class RoundResult:
    """
    How one round of a campaign went.
    """

    method: CampaignMethod
    """
    How the campaign chose its trials.
    """

    round_index: int
    """
    The round, the first being ``0``.
    """

    success_rate: float
    """
    The share of the trials of the round that succeeded.
    """

    best_score: float | None
    """
    The best score of a successful trial of this or an earlier round; ``None`` while
    none succeeded.
    """

    number_of_successful_structures: int
    """
    How many different structures succeeded in this or an earlier round.
    """

    choosing_time: float
    """
    How long choosing the trials of the round took, learning from the earlier ones
    included, in seconds.
    """


# %% the evaluation

TrialWithStepsTypeVar = TypeVar("TrialWithStepsTypeVar", bound=TrialWithSteps)
FlatTrialTypeVar = TypeVar("FlatTrialTypeVar", bound=Trial)


@dataclass(kw_only=True)
class CampaignEvaluation(
    Generic[TrialWithStepsTypeVar, FlatTrialTypeVar], SubClassSafeGeneric, ABC
):
    """
    Runs one campaign per method for :attr:`number_of_rounds` rounds.

    Every campaign starts from the same first round of :attr:`first_round_size` explored
    trials, performed once, then tries :attr:`trials_per_round` trials a round.
    """

    structure_space: StructureSpace
    """
    The structures and parameters that may be tried.
    """

    number_of_rounds: int = 5
    """
    How many rounds every campaign runs, the first included.
    """

    first_round_size: int = 200
    """
    How many explored trials the first round tries.
    """

    trials_per_round: int = 200
    """
    How many trials every later round tries.
    """

    exploration_share: float = 0.2
    """
    The share of the trials of a later round that explore.
    """

    seed: int = 0
    """
    Seeds the draws and the performers, the same for every method; the performer of the
    first round is seeded by it and those of the later rounds by the next seed.
    """

    joint_probability_tree_learning: LearningMethod = field(
        default_factory=lambda: LayeredLearning(
            method=JointProbabilityTree(minimum_samples_per_leaf=5), folds_layers=True
        )
    )
    """
    What the joint probability trees of the trials with steps are fitted with; where few
    trials succeeded, larger leaves mix the steps of different successes.
    """

    random_sum_product_network_learning: LearningMethod = field(
        default_factory=lambda: RandomRegionGraphLearning(
            convergence=Convergence(maximum_epochs=30)
        )
    )
    """
    What the RAT-SPNs of the class and of every part are fitted with.
    """

    @abstractmethod
    def create_seeded_performer(self, *, seed: int) -> TrialPerformer:
        """
        :param seed: Seeds the performer.
        :return: Performs trials with steps.
        """

    @abstractmethod
    def create_flat_performer(self, *, seed: int) -> TrialPerformer:
        """
        :param seed: Seeds the performer.
        :return: Performs flat trials.
        """

    @property
    @abstractmethod
    def flat_space(self) -> ParameterSpace:
        """
        The trials of :attr:`structure_space`, with the structure as plain parameters.
        """

    @abstractmethod
    def to_flat_parameters(self, *, parameters: ParametersWithSteps) -> TrialParameters:
        """
        :param parameters: A structure and its parameters.
        :return: The same, with the structure as plain parameters.
        """

    def to_flat_trial(self, *, trial: TrialWithStepsTypeVar) -> FlatTrialTypeVar:
        """
        :param trial: A trial with steps.
        :return: The same trial, with its structure as plain parameters.
        """
        return self.get_type_of_generic_parameter(parameter=FlatTrialTypeVar)(
            parameters=self.to_flat_parameters(
                parameters=self.structure_space.parameters_with_steps_type(
                    trial_parameters=trial.parameters, steps=trial.steps
                )
            ),
            measurements=trial.measurements,
            succeeded=trial.succeeded,
        )

    @classproperty
    @abstractmethod
    def trial_model_type(cls) -> type[TrialModel]:
        """
        The model of the trials with steps.
        """

    @classproperty
    @abstractmethod
    def flat_trial_model_type(cls) -> type[TrialModel]:
        """
        The model of the flat trials.
        """

    @abstractmethod
    def structure_key(
        self, *, trial: TrialWithStepsTypeVar | FlatTrialTypeVar
    ) -> Hashable:
        """
        :param trial: A trial, with steps or flat.
        :return: What the trials of one structure share and those of others do not.
        """

    @abstractmethod
    def score(self, *, trial: TrialWithStepsTypeVar | FlatTrialTypeVar) -> float:
        """
        :param trial: A trial, with steps or flat.
        :return: How well the trial did; higher is better.
        """

    def run_campaigns(self) -> list[RoundResult]:
        """
        :return: The result of every round of every method, method by method.
        """
        first_round = self.perform_first_round()
        return [
            result
            for method in CampaignMethod
            for result in (
                self.run_flat_campaign(method=method, first_round=first_round)
                if method.is_flat
                else self.run_structure_campaign(method=method, first_round=first_round)
            )
        ]

    def perform_first_round(self) -> list[TrialWithStepsTypeVar]:
        """
        :return: The explored trials every campaign starts from.
        """
        performer = self.create_seeded_performer(seed=self.seed)
        return [
            performer.perform(parameters=parameters)
            for parameters in self.draw_explored_parameters(
                round_index=0, number_of_draws=self.first_round_size
            )
        ]

    def draw_explored_parameters(
        self, *, round_index: int, number_of_draws: int
    ) -> list[ParametersWithSteps]:
        """
        :param round_index: The round the trials are for.
        :param number_of_draws: How many trials to draw.
        :return: Structures and parameters drawn uniformly, the same for every method.
        """
        return StructureThenParameters(
            structure_space=self.structure_space,
            number_of_draws=number_of_draws,
            draw_seed=self.seed + round_index,
        ).parameters_to_try()

    def create_method_model(
        self, *, method: CampaignMethod, trials: list[TrialWithStepsTypeVar]
    ) -> TrialModel | None:
        """
        :param method: How the campaign chooses its trials, other than flat.
        :param trials: The trials of the earlier rounds.
        :return: The model the method draws from; none for exploring only.
        """
        if method is CampaignMethod.EXPLORING_ONLY:
            return None
        if method is CampaignMethod.STRUCTURE_FROM_JOINT_PROBABILITY_TREES:
            return self.trial_model_type(
                trials=trials, learning_method=self.joint_probability_tree_learning
            )
        return self.trial_model_type(
            trials=trials,
            learning_method=self.random_sum_product_network_learning,
            part_learning_methods=PartLearningMethods(
                default=self.random_sum_product_network_learning
            ),
        )

    def run_structure_campaign(
        self, *, method: CampaignMethod, first_round: list[TrialWithStepsTypeVar]
    ) -> list[RoundResult]:
        """
        :param method: How the campaign chooses its trials, other than flat.
        :param first_round: The explored trials the campaign starts from.
        :return: The result of every round of a campaign of trials with steps.
        """
        performer = self.create_seeded_performer(seed=self.seed + 1)
        trials = list(first_round)
        results = [
            self.summarize_round(
                method=method,
                round_index=0,
                round_trials=first_round,
                trials=trials,
                choosing_time=0.0,
            )
        ]
        for round_index in range(1, self.number_of_rounds):
            start = time.perf_counter()
            parameters = StructureThenParameters(
                structure_space=self.structure_space,
                trial_model=self.create_method_model(method=method, trials=trials),
                number_of_draws=self.trials_per_round,
                exploration_share=self.exploration_share,
                draw_seed=self.seed + round_index,
            ).parameters_to_try()
            choosing_time = time.perf_counter() - start
            round_trials = [performer.perform(parameters=drawn) for drawn in parameters]
            trials += round_trials
            results.append(
                self.summarize_round(
                    method=method,
                    round_index=round_index,
                    round_trials=round_trials,
                    trials=trials,
                    choosing_time=choosing_time,
                )
            )
        return results

    def run_flat_campaign(
        self, *, method: CampaignMethod, first_round: list[TrialWithStepsTypeVar]
    ) -> list[RoundResult]:
        """
        :param method: How the campaign chooses its flat trials.
        :param first_round: The explored trials the campaign starts from.
        :return: The result of every round of a campaign of flat trials.
        """
        performer = self.create_flat_performer(seed=self.seed + 1)
        trials = [self.to_flat_trial(trial=trial) for trial in first_round]
        results = [
            self.summarize_round(
                method=method,
                round_index=0,
                round_trials=trials,
                trials=trials,
                choosing_time=0.0,
            )
        ]
        for round_index in range(1, self.number_of_rounds):
            start = time.perf_counter()
            parameters = self.draw_flat_parameters(
                method=method, round_index=round_index, trials=trials
            )
            choosing_time = time.perf_counter() - start
            round_trials = [performer.perform(parameters=drawn) for drawn in parameters]
            trials += round_trials
            results.append(
                self.summarize_round(
                    method=method,
                    round_index=round_index,
                    round_trials=round_trials,
                    trials=trials,
                    choosing_time=choosing_time,
                )
            )
        return results

    def draw_flat_parameters(
        self,
        *,
        method: CampaignMethod,
        round_index: int,
        trials: list[FlatTrialTypeVar],
    ) -> list[TrialParameters]:
        """
        :param method: How the campaign chooses its flat trials.
        :param round_index: The round the trials are for.
        :param trials: The trials of the earlier rounds.
        :return: The parameters of the round: explored ones, and, once a trial
            succeeded, others drawn near the successful trials.
        """
        number_exploited = (
            self.trials_per_round
            - round(self.exploration_share * self.trials_per_round)
            if any(trial.succeeded for trial in trials)
            else 0
        )
        explored = [
            self.to_flat_parameters(parameters=parameters)
            for parameters in self.draw_explored_parameters(
                round_index=round_index,
                number_of_draws=self.trials_per_round - number_exploited,
            )
        ]
        if number_exploited == 0:
            return explored
        model = self.flat_trial_model_type(trials=trials)
        registry = (
            model.registry_near_successes()
            if method is CampaignMethod.FLAT_NEAR_SUCCESSES
            else model.registry_near_successes(learning_method=model.learning_method)
        )
        np.random.seed(self.seed + round_index)
        return explored + self.flat_space.drawn_parameters(
            number_of_draws=number_exploited, model_registry=registry
        )

    def summarize_round(
        self,
        *,
        method: CampaignMethod,
        round_index: int,
        round_trials: list[TrialWithStepsTypeVar] | list[FlatTrialTypeVar],
        trials: list[TrialWithStepsTypeVar] | list[FlatTrialTypeVar],
        choosing_time: float,
    ) -> RoundResult:
        """
        :param method: How the campaign chose its trials.
        :param round_index: The round.
        :param round_trials: The trials of the round.
        :param trials: The trials of the round and of every earlier one.
        :param choosing_time: How long choosing the trials of the round took.
        :return: How the round went.
        """
        successful = [trial for trial in trials if trial.succeeded]
        return RoundResult(
            method=method,
            round_index=round_index,
            success_rate=float(np.mean([trial.succeeded for trial in round_trials])),
            best_score=(
                max(self.score(trial=trial) for trial in successful)
                if successful
                else None
            ),
            number_of_successful_structures=len(
                {self.structure_key(trial=trial) for trial in successful}
            ),
            choosing_time=choosing_time,
        )
