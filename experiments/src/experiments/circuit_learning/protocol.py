"""
The protocol every method of the circuit learning benchmark is evaluated by: the same
number of configurations searched, the same choice among them, the same seeds and the
same missing values.
"""

from __future__ import annotations

# %% imports
from dataclasses import dataclass

from krrood.probabilistic_models.seed_sequence import ComparableSeedSequence

from experiments.circuit_learning.datasets import BenchmarkDataset, DatasetName
from experiments.circuit_learning.exceptions import NoConfigurationLearnedError
from experiments.circuit_learning.methods import (
    BenchmarkMethod,
    BenchmarkMethods,
    LearningMethod,
)
from experiments.circuit_learning.records import BenchmarkRun, RunKind
from experiments.circuit_learning.rows import TrainingResult
from experiments.circuit_learning.settings import ComputationSetting

# %% protocol


@dataclass(kw_only=True)
class EvaluationProtocol:
    """
    The runs that evaluate a method: a search over its configurations with the first
    seed, then trainings of the configuration that fits the validation rows best.
    """

    configurations_per_method: int = 4
    """
    The most configurations of a method that are tried.
    """

    seeds: tuple[int, ...] = (69, 70, 71)
    """
    The entropies of the seed sequences the chosen configuration is trained with.
    """

    missing_fractions: tuple[float, ...] = (0.25, 0.5)
    """
    The fractions of missing training values the chosen configuration also learns from.
    """

    def configurations(self, *, method: BenchmarkMethod) -> list[BenchmarkMethod]:
        """
        :param method: A method.
        :return: The configurations of the method that are tried.
        """
        return method.configurations()[: self.configurations_per_method]

    def search_runs(
        self,
        *,
        dataset: DatasetName,
        method: BenchmarkMethod,
        setting: ComputationSetting,
    ) -> list[BenchmarkRun]:
        """
        :param dataset: The dataset.
        :param method: The method.
        :param setting: The setting it learns in.
        :return: The training of every configuration with the first seed.
        """
        return [
            BenchmarkRun(
                kind=RunKind.SEARCH,
                dataset=dataset,
                method=method.name,
                setting=setting,
                seed=self.seeds[0],
                configuration=configuration,
            )
            for configuration in range(len(self.configurations(method=method)))
        ]

    def repeated_runs(
        self,
        *,
        dataset: DatasetName,
        method: LearningMethod,
        setting: ComputationSetting,
    ) -> list[BenchmarkRun]:
        """
        :param dataset: The dataset.
        :param method: The name of the method.
        :param setting: The setting it learns in.
        :return: The trainings of the chosen configuration with every seed the search
            did not use.
        """
        return [
            BenchmarkRun(
                kind=RunKind.TRAINING,
                dataset=dataset,
                method=method,
                setting=setting,
                seed=seed,
            )
            for seed in self.seeds[1:]
        ]

    def missing_value_runs(
        self,
        *,
        dataset: DatasetName,
        method: LearningMethod,
        setting: ComputationSetting,
    ) -> list[BenchmarkRun]:
        """
        :param dataset: The dataset.
        :param method: The name of a method that learns from missing values.
        :param setting: The setting it learns in.
        :return: The trainings of the chosen configuration with every seed and fraction
            of missing values.
        """
        return [
            BenchmarkRun(
                kind=RunKind.TRAINING,
                dataset=dataset,
                method=method,
                setting=setting,
                seed=seed,
                missing_fraction=missing_fraction,
            )
            for missing_fraction in self.missing_fractions
            for seed in self.seeds
        ]


# %% choice of the configuration


@dataclass(kw_only=True)
class ConfigurationChoice:
    """
    The choice of the configuration of every method on every dataset by its search.
    """

    results: list[TrainingResult]
    """
    The measured trainings, of which those of a search are read.
    """

    def chosen_result(self, *, run: BenchmarkRun) -> TrainingResult:
        """
        :param run: A run of the chosen configuration of a method on a dataset.
        :return: The search training with the best validation score, the first of equal
            ones.
        :raises NoConfigurationLearnedError: If no configuration learned a circuit.
        """
        candidates = [
            result
            for result in self.results
            if result.run.kind is RunKind.SEARCH
            and result.run.dataset is run.dataset
            and result.run.method is run.method
        ]
        if not candidates:
            raise NoConfigurationLearnedError(run=run)
        return min(
            sorted(candidates, key=lambda result: result.run.configuration),
            key=lambda result: (
                -result.validation_score.possible_rows,
                -result.validation_score.mean_log_likelihood_of_possible_rows,
            ),
        )


# %% what a run learns from and with


@dataclass(kw_only=True)
class RunInputs:
    """
    The configured method of a training run and the dataset it learns from.
    """

    run: BenchmarkRun
    """
    The training run.
    """

    configuration: int
    """
    The position of the configuration among those of the method.
    """

    @property
    def seed_sequence(self) -> ComparableSeedSequence:
        """
        :return: The seed sequence of the method.
        """
        return ComparableSeedSequence(entropy=(self.run.seed,))

    @property
    def missing_values_seed_sequence(self) -> ComparableSeedSequence:
        """
        :return: The child of :attr:`seed_sequence` the missing values are drawn from,
            which no method draws from.
        """
        [*_, missing_values_seed_sequence] = self.seed_sequence.children(number=4)
        return missing_values_seed_sequence

    def configured_method(self) -> BenchmarkMethod:
        """
        :return: The method in the configuration, with the seed of the run.
        """
        method = BenchmarkMethods().find(name=self.run.method)
        method.seed_sequence = self.seed_sequence
        return method.configurations()[self.configuration]

    def visible_dataset(self, *, dataset: BenchmarkDataset) -> BenchmarkDataset:
        """
        :param dataset: The complete dataset of the run.
        :return: The dataset with the missing values of the run.
        """
        if self.run.missing_fraction == 0:
            return dataset
        return dataset.hide_training_values(
            fraction=self.run.missing_fraction,
            seed_sequence=self.missing_values_seed_sequence,
        )
