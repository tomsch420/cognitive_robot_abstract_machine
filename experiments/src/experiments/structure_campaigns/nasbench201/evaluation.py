"""
Comparing how quickly campaigns find cells that train accurately enough in time, round
after round, each round learning from the trials of every earlier one.
"""

from __future__ import annotations

import dataclasses
import enum
import time
from dataclasses import dataclass, field

import numpy as np

from krrood.parametrization.trials.structure_campaigns import StructureThenParameters
from krrood.probabilistic_models.learning.learning_method import LearningMethod
from krrood.probabilistic_models.learning.parameters.training_schedule import (
    Convergence,
)
from krrood.probabilistic_models.learning.structure.region_graph.random_region_graph_learning import (
    RandomRegionGraphLearning,
)
from krrood.probabilistic_models.probabilistic_circuit.relational.part_learning_methods import (
    PartLearningMethods,
)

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

# %% what is compared


class CampaignMethod(enum.StrEnum):
    """
    How a campaign chooses the trials of its next round.
    """

    STRUCTURE_FROM_JOINT_PROBABILITY_TREES = "structure, then parameters (JPT)"
    """
    The structure, then the epochs, drawn from folded joint probability trees of the
    successful trials.
    """

    STRUCTURE_FROM_RANDOM_SUM_PRODUCT_NETWORKS = "structure, then parameters (RAT-SPN)"
    """
    The structure, then the epochs, drawn from RAT-SPNs of the successful trials.
    """

    EXPLORING_ONLY = "exploring only"
    """
    Every cell and its epochs drawn uniformly.
    """

    FLAT_NEAR_SUCCESSES = "flat, near successes"
    """
    The operations of the cell as plain parameters, drawn from kernels on the successful
    trials.
    """

    FLAT_FROM_JOINT_PROBABILITY_TREES = "flat (JPT)"
    """
    The operations of the cell as plain parameters, drawn from folded joint probability
    trees of the successful trials.
    """

    @property
    def is_flat(self) -> bool:
        """
        Whether the method takes the operations of the cell as plain parameters.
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

    best_validation_accuracy: float | None
    """
    The best validation accuracy of a successful trial of this or an earlier round;
    ``None`` while none succeeded.
    """

    number_of_successful_cells: int
    """
    How many different cells succeeded in this or an earlier round.
    """

    choosing_time: float
    """
    How long choosing the trials of the round took, learning from the earlier ones
    included, in seconds.
    """


# %% the evaluation


@dataclass(kw_only=True)
class CampaignEvaluation:
    """
    Runs one campaign per method for :attr:`number_of_rounds` rounds of
    :attr:`trials_per_round` trials; the first round of every campaign explores the same
    cells.
    """

    performer: TabulatedCellTraining
    """
    Trains the cells and judges whether they succeed; every campaign gets a copy whose
    seeds of the training runs are drawn from :attr:`seed`.
    """

    number_of_rounds: int = 5
    """
    How many rounds every campaign runs.
    """

    trials_per_round: int = 200
    """
    How many trials every round tries.
    """

    exploration_share: float = 0.2
    """
    The share of the trials of a later round that explore.
    """

    seed: int = 0
    """
    Seeds the draws and the seeds of the training runs, the same for every method.
    """

    random_sum_product_network_learning: LearningMethod = field(
        default_factory=lambda: RandomRegionGraphLearning(
            convergence=Convergence(maximum_epochs=30)
        )
    )
    """
    What the RAT-SPNs of the class and of every part are fitted with.
    """

    structure_space: CellStructureSpace = field(default_factory=CellStructureSpace)
    """
    The cells and epochs that may be tried.
    """

    def run_campaigns(self) -> list[RoundResult]:
        """
        :return: The result of every round of every method, method by method.
        """
        return [
            result
            for method in CampaignMethod
            for result in (
                self.run_flat_campaign(method=method)
                if method.is_flat
                else self.run_structure_campaign(method=method)
            )
        ]

    def create_seeded_performer(self) -> TabulatedCellTraining:
        """
        :return: Trains the cells of a campaign, seeded alike for every method.
        """
        return dataclasses.replace(
            self.performer, generator=np.random.default_rng(self.seed)
        )

    def draw_explored_parameters(
        self, *, round_index: int, number_of_draws: int
    ) -> list[CellTrainingParameters]:
        """
        :param round_index: The round the trials are for.
        :param number_of_draws: How many trials to draw.
        :return: Cells and epochs drawn uniformly, the same for every method.
        """
        return StructureThenParameters(
            structure_space=self.structure_space,
            number_of_draws=number_of_draws,
            draw_seed=self.seed + round_index,
        ).parameters_to_try()

    def create_trial_model(
        self, *, method: CampaignMethod, trials: list[CellTraining]
    ) -> ModelOfCellTrainings | None:
        """
        :param method: How the campaign chooses its trials.
        :param trials: The trials of the earlier rounds.
        :return: The model the method draws from; none for exploring only.
        """
        if method is CampaignMethod.EXPLORING_ONLY:
            return None
        if method is CampaignMethod.STRUCTURE_FROM_JOINT_PROBABILITY_TREES:
            return ModelOfCellTrainings(trials=trials)
        return ModelOfCellTrainings(
            trials=trials,
            learning_method=self.random_sum_product_network_learning,
            part_learning_methods=PartLearningMethods(
                self.random_sum_product_network_learning
            ),
        )

    def run_structure_campaign(self, *, method: CampaignMethod) -> list[RoundResult]:
        """
        :param method: How the campaign chooses its trials, other than flat.
        :return: The result of every round of a campaign of trials with steps.
        """
        performer = self.create_seeded_performer()
        trials: list[CellTraining] = []
        results = []
        for round_index in range(self.number_of_rounds):
            start = time.perf_counter()
            parameters = (
                StructureThenParameters(
                    structure_space=self.structure_space,
                    trial_model=self.create_trial_model(method=method, trials=trials),
                    number_of_draws=self.trials_per_round,
                    exploration_share=self.exploration_share,
                    draw_seed=self.seed + round_index,
                ).parameters_to_try()
                if trials
                else self.draw_explored_parameters(
                    round_index=round_index, number_of_draws=self.trials_per_round
                )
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

    def run_flat_campaign(self, *, method: CampaignMethod) -> list[RoundResult]:
        """
        :param method: How the campaign chooses its flat trials.
        :return: The result of every round of a campaign of flat trials.
        """
        cell_performer = self.create_seeded_performer()
        performer = TabulatedFlatCellTraining(
            table=cell_performer.table,
            accuracy_threshold=cell_performer.accuracy_threshold,
            training_time_budget=cell_performer.training_time_budget,
            generator=cell_performer.generator,
        )
        trials: list[FlatCellTraining] = []
        results = []
        for round_index in range(self.number_of_rounds):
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
        trials: list[FlatCellTraining],
    ) -> list[FlatCellParameters]:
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
            FlatCellParameters.from_cell_training_parameters(parameters=parameters)
            for parameters in self.draw_explored_parameters(
                round_index=round_index,
                number_of_draws=self.trials_per_round - number_exploited,
            )
        ]
        if number_exploited == 0:
            return explored
        model = ModelOfFlatCellTrainings(trials=trials)
        registry = (
            model.registry_near_successes()
            if method is CampaignMethod.FLAT_NEAR_SUCCESSES
            else model.registry_near_successes(learning_method=model.learning_method)
        )
        np.random.seed(self.seed + round_index)
        return explored + FlatCellSpace().drawn_parameters(
            number_of_draws=number_exploited, model_registry=registry
        )

    @staticmethod
    def summarize_round(
        *,
        method: CampaignMethod,
        round_index: int,
        round_trials: list[CellTraining] | list[FlatCellTraining],
        trials: list[CellTraining] | list[FlatCellTraining],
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
        successful_accuracies = [
            trial.measurements.validation_accuracy for trial in successful
        ]
        return RoundResult(
            method=method,
            round_index=round_index,
            success_rate=float(np.mean([trial.succeeded for trial in round_trials])),
            best_validation_accuracy=(
                max(successful_accuracies) if successful_accuracies else None
            ),
            number_of_successful_cells=len(
                {
                    (
                        trial.parameters.operations
                        if isinstance(trial, FlatCellTraining)
                        else tuple(step.operation_kind for step in trial.steps)
                    )
                    for trial in successful
                }
            ),
            choosing_time=choosing_time,
        )
