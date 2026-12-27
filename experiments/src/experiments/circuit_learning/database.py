"""
The database a run of the circuit learning benchmark keeps its records and measured rows
in, shared by every process of the run.
"""

from __future__ import annotations

# %% imports
from dataclasses import dataclass

from krrood.entity_query_language.factories import an, entity, variable

from experiments.circuit_learning.datasets import DatasetName
from experiments.circuit_learning.methods import LearningMethod
from experiments.circuit_learning.protocol import ConfigurationChoice
from experiments.circuit_learning.records import BenchmarkRun, RunKind, RunRecord
from experiments.circuit_learning.rows import TrainedCircuit, TrainingResult
from experiments.experiment_definitions import ExperimentDatabase
from krrood.probabilistic_models.probabilistic_circuit.tensorized.layered_probabilistic_circuit import (
    LayeredProbabilisticCircuit,
)

# %% database


@dataclass(kw_only=True)
class BenchmarkDatabase(ExperimentDatabase):
    """
    An SQLite database of the runs, circuits and rows of one benchmark.
    """

    def run_records(self) -> list[RunRecord]:
        """
        :return: Every run that ended, in the order they were stored.
        """
        return self.stored(record_type=RunRecord)

    def search_results(
        self, *, dataset: DatasetName, method: LearningMethod
    ) -> list[TrainingResult]:
        """
        :param dataset: A dataset.
        :param method: A method.
        :return: The finished trainings of the search over the configurations of the
            method on the dataset.
        """
        result = variable(TrainingResult, domain=None)
        return self.matching(
            query=an(
                entity(result).where(
                    result.run.kind == RunKind.SEARCH,
                    result.run.dataset == dataset,
                    result.run.method == method,
                )
            )
        )

    def chosen_result(self, *, run: BenchmarkRun) -> TrainingResult:
        """
        :param run: A run of the chosen configuration of a method on a dataset.
        :return: The training of the search that chose the configuration, see
            :meth:`ConfigurationChoice.chosen_result`.
        """
        return ConfigurationChoice(
            results=self.search_results(dataset=run.dataset, method=run.method)
        ).chosen_result(run=run)

    def configuration(self, *, run: BenchmarkRun) -> int:
        """
        :param run: A run whose search has ended, if it is not part of one.
        :return: The position of its configuration among those of its method.
        """
        if run.configuration is not None:
            return run.configuration
        return self.chosen_result(run=run).run.configuration

    def trained_circuit(
        self, *, training_run: BenchmarkRun
    ) -> LayeredProbabilisticCircuit:
        """
        :param training_run: A training run that finished.
        :return: The circuit it learned, that of the last attempt if there were several.
        """
        trained = variable(TrainedCircuit, domain=None)
        run, setting = trained.run, training_run.setting
        [*_, latest] = self.matching(
            query=an(
                entity(trained).where(
                    run.kind == training_run.kind,
                    run.dataset == training_run.dataset,
                    run.method == training_run.method,
                    run.seed == training_run.seed,
                    run.configuration == training_run.configuration,
                    run.missing_fraction == training_run.missing_fraction,
                    run.setting.array_library == setting.array_library,
                    run.setting.device == setting.device,
                    run.setting.floating_point_type == setting.floating_point_type,
                    run.setting.edge_representation == setting.edge_representation,
                )
            )
        )
        return latest.circuit
