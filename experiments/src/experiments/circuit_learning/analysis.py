"""
The results of the survey of circuit learning methods, read from the database of a
benchmark by its evaluation protocol, and the tables they are presented in.
"""

from __future__ import annotations

# %% imports
from dataclasses import dataclass, field
from functools import cached_property
from pathlib import Path

import numpy as np
import numpy.typing as npt
from typing_extensions import Self

from experiments.circuit_learning.database import BenchmarkDatabase
from experiments.circuit_learning.datasets import (
    DatasetKind,
    DatasetName,
    DatasetSources,
)
from experiments.circuit_learning.latex_table import LatexTable
from experiments.circuit_learning.methods import LearningMethod, LikelihoodQuality
from experiments.circuit_learning.protocol import ConfigurationChoice
from experiments.circuit_learning.ranks import RankComparison
from experiments.circuit_learning.records import (
    BenchmarkRun,
    RunKind,
    RunRecord,
)
from experiments.circuit_learning.rows import (
    BenchmarkConfiguration,
    ConditioningSpeedResult,
    ExactQueriesResult,
    LikelihoodSpeedResult,
    Query,
    SamplingSpeedResult,
    TrainingResult,
    TruncationSpeedResult,
)
from experiments.circuit_learning.settings import ComputationSetting
from experiments.experiment_definitions import RunStatus, Unit

# %% repeated trainings


@dataclass(kw_only=True, frozen=True)
class TrainingCase:
    """
    What a chosen configuration is trained on, once per seed.
    """

    dataset: DatasetName
    """
    The dataset.
    """

    method: LearningMethod
    """
    The method.
    """

    missing_fraction: float = 0.0
    """
    The fraction of the training values that are missing.
    """


@dataclass(kw_only=True)
class RepeatedTraining:
    """
    The trainings of one case, one per seed.
    """

    results: list[TrainingResult] = field(default_factory=list)
    """
    The measured trainings.
    """

    @property
    def test_log_likelihoods(self) -> npt.NDArray[np.float64]:
        """
        :return: For every seed the mean log-likelihood of the test rows of positive
            likelihood.
        """
        return np.array(
            [
                result.average_test_log_likelihood_of_supported_rows
                for result in self.results
            ]
        )

    @property
    def fraction_without_support(self) -> float:
        """
        :return: The fraction of test rows of likelihood zero, averaged over the seeds.
        """
        return float(
            np.mean(
                [
                    result.fraction_of_test_rows_without_support
                    for result in self.results
                ]
            )
        )

    @property
    def quality(self) -> LikelihoodQuality:
        """
        :return: What methods are ranked by on the test rows, larger is better.
        """
        return LikelihoodQuality.from_impossible_rows(
            fraction_of_impossible_rows=self.fraction_without_support,
            mean_log_likelihood_of_possible_rows=float(
                self.test_log_likelihoods.mean()
            ),
        )

    @property
    def training_seconds(self) -> float:
        """
        :return: The median time of a training.
        """
        return float(
            np.median(
                [result.training_duration.total_seconds() for result in self.results]
            )
        )

    def to_latex(self) -> str:
        """
        :return: The mean and standard deviation of the log-likelihood over the seeds,
            with an asterisk if some test rows have likelihood zero.
        """
        spread = (
            rf"\pm {self.test_log_likelihoods.std(ddof=1):.2f}"
            if len(self.results) > 1
            else ""
        )
        mark = "^{*}" if self.fraction_without_support > 0 else ""
        return f"${self.test_log_likelihoods.mean():.2f}{mark}{spread}$"


# %% results of the survey


@dataclass(kw_only=True)
class SurveyResults:
    """
    The measured rows of a benchmark, read by its evaluation protocol.
    """

    trainings: list[TrainingResult]
    """
    The measured trainings.
    """

    run_records: list[RunRecord] = field(default_factory=list)
    """
    How the runs ended.
    """

    exact_queries: list[ExactQueriesResult] = field(default_factory=list)
    """
    The queries the chosen circuits answer exactly.
    """

    likelihood_speeds: list[LikelihoodSpeedResult] = field(default_factory=list)
    """
    The speeds of the likelihood of the chosen circuits.
    """

    sampling_speeds: list[SamplingSpeedResult] = field(default_factory=list)
    """
    The speeds of drawing samples from the chosen circuits.
    """

    conditioning_speeds: list[ConditioningSpeedResult] = field(default_factory=list)
    """
    The times of conditioning the chosen circuits.
    """

    truncation_speeds: list[TruncationSpeedResult] = field(default_factory=list)
    """
    The times of truncating the chosen circuits.
    """

    @classmethod
    def from_database(cls, *, database: BenchmarkDatabase) -> Self:
        """
        :param database: The database of a benchmark.
        :return: The rows it stores.
        """
        return cls(
            trainings=database.stored(record_type=TrainingResult),
            run_records=database.run_records(),
            exact_queries=database.stored(record_type=ExactQueriesResult),
            likelihood_speeds=database.stored(record_type=LikelihoodSpeedResult),
            sampling_speeds=database.stored(record_type=SamplingSpeedResult),
            conditioning_speeds=database.stored(record_type=ConditioningSpeedResult),
            truncation_speeds=database.stored(record_type=TruncationSpeedResult),
        )

    @cached_property
    def chosen_searches(self) -> dict[TrainingCase, BenchmarkRun]:
        """
        :return: The search run of the chosen configuration of every method on every
            dataset where a configuration learned a circuit.
        """
        choice = ConfigurationChoice(results=self.trainings)
        cases = {
            TrainingCase(dataset=result.run.dataset, method=result.run.method): result
            for result in self.trainings
            if result.run.kind is RunKind.SEARCH
        }
        return {
            case: choice.chosen_result(run=result.run).run
            for case, result in cases.items()
        }

    @cached_property
    def repeated_trainings(self) -> dict[TrainingCase, RepeatedTraining]:
        """
        :return: The trainings of the chosen configuration of every case, in the setting
            of the search, of a run that was measured again only the last one.
        """
        repeated: dict[TrainingCase, RepeatedTraining] = {}
        last_trainings = {training.run: training for training in self.trainings}
        for run, training in last_trainings.items():
            chosen = self.chosen_searches.get(
                TrainingCase(dataset=run.dataset, method=run.method)
            )
            if chosen is None or run.setting != chosen.setting:
                continue
            if run.kind is RunKind.SEARCH and run != chosen:
                continue
            case = TrainingCase(
                dataset=run.dataset,
                method=run.method,
                missing_fraction=run.missing_fraction,
            )
            repeated.setdefault(case, RepeatedTraining()).results.append(training)
        return repeated

    def cut_off_trainings(self, *, method: LearningMethod) -> int:
        """
        :param method: A method.
        :return: How many of its trainings a limit ended, with or without a circuit.
        """
        stopped = {
            record.run.key
            for record in self.run_records
            if record.run.method is method
            and record.run.kind is not RunKind.QUERIES
            and record.status is RunStatus.TIMED_OUT
        }
        cut_off = {
            training.run.key
            for training in self.trainings
            if training.run.method is method and training.is_cut_off
        }
        return len(stopped | cut_off)

    @cached_property
    def cases_beyond_limits(self) -> set[TrainingCase]:
        """
        :return: The cases of complete rows that no configuration learned a circuit on
            within the time and memory of a run.
        """
        ended = {
            TrainingCase(dataset=record.run.dataset, method=record.run.method)
            for record in self.run_records
            if record.run.kind is RunKind.SEARCH
            and record.status in (RunStatus.TIMED_OUT, RunStatus.OUT_OF_MEMORY)
        }
        return ended - set(self.chosen_searches)

    @cached_property
    def datasets(self) -> list[DatasetName]:
        """
        :return: The datasets some method learned a circuit on, in the order of the
            benchmark.
        """
        learned = {case.dataset for case in self.chosen_searches}
        return [name for name in DatasetName if name in learned]

    @cached_property
    def methods(self) -> list[LearningMethod]:
        """
        :return: The methods that learned a circuit, by their mean rank, the best first.
        """
        learned = {case.method for case in self.chosen_searches}
        comparison = self.ranks(
            datasets=self.datasets,
            methods=[name for name in LearningMethod if name in learned],
        )
        order = np.argsort(comparison.mean_ranks, kind="stable")
        return [comparison.methods[position] for position in order]

    @property
    def methods_ranked_on_every_dataset(self) -> list[LearningMethod]:
        """
        :return: The methods with a rank on every dataset, see :meth:`ranks`.
        """
        ranks = self.ranks(datasets=self.datasets, methods=self.methods).ranks
        return [
            method
            for method, is_ranked in zip(self.methods, ~np.isnan(ranks).any(axis=0))
            if is_ranked
        ]

    def trainings_of_method(
        self, *, method: LearningMethod
    ) -> dict[DatasetName, RepeatedTraining]:
        """
        :param method: A method.
        :return: Its trainings from complete rows, by dataset.
        """
        return {
            dataset: self.repeated_trainings[case]
            for dataset in self.datasets
            for case in [TrainingCase(dataset=dataset, method=method)]
            if case in self.repeated_trainings
        }

    def ranks(
        self, *, datasets: list[DatasetName], methods: list[LearningMethod]
    ) -> RankComparison:
        """
        :param datasets: The datasets to rank on.
        :param methods: The methods to rank among each other.
        :return: Their ranks by :attr:`RepeatedTraining.quality`; the methods of
            :attr:`cases_beyond_limits` share the last rank on the dataset.
        """
        trainings = {
            method: self.trainings_of_method(method=method) for method in methods
        }
        return RankComparison.from_qualities(
            methods=methods,
            qualities=[
                {
                    method: of_method[dataset].quality
                    for method, of_method in trainings.items()
                    if dataset in of_method
                }
                | {
                    method: LikelihoodQuality.from_impossible_rows(
                        fraction_of_impossible_rows=1.0,
                        mean_log_likelihood_of_possible_rows=-np.inf,
                    )
                    for method in methods
                    if TrainingCase(dataset=dataset, method=method)
                    in self.cases_beyond_limits
                }
                for dataset in datasets
            ],
        )

    def datasets_by_kind(self) -> dict[DatasetKind, list[DatasetName]]:
        """
        :return: The datasets of every kind that some method learned a circuit on.
        """
        sources = DatasetSources(cache_directory=Path())
        result: dict[DatasetKind, list[DatasetName]] = {}
        for name in self.datasets:
            result.setdefault(sources.find(name=name).kind, []).append(name)
        return result


# %% tables


@dataclass(kw_only=True)
class SurveyTables:
    """
    The tables of the survey, their methods in the order of the mean rank.
    """

    results: SurveyResults
    """
    The results of the survey.
    """

    def method_labels(self) -> list[str]:
        """
        :return: The number and name of every method.
        """
        return [
            f"{number}. {method}"
            for number, method in enumerate(self.results.methods, start=1)
        ]

    def summary(self) -> LatexTable:
        """
        :return: For every method its mean rank on all datasets and on those of every
            kind, on how many it learned a circuit, how many trainings a limit ended, and
            the medians of the training time and the number of parameters.
        """
        by_kind = self.results.datasets_by_kind()
        mean_ranks = [
            self.results.ranks(
                datasets=datasets, methods=self.results.methods
            ).mean_ranks
            for datasets in [self.results.datasets, *by_kind.values()]
        ]
        cells = []
        for position, method in enumerate(self.results.methods):
            trainings = self.results.trainings_of_method(method=method).values()
            seconds = np.median([training.training_seconds for training in trainings])
            parameters = np.median(
                [training.results[0].number_of_parameters for training in trainings]
            )
            cells.append(
                [
                    self.method_labels()[position],
                    *(
                        "" if np.isnan(ranks[position]) else f"{ranks[position]:.1f}"
                        for ranks in mean_ranks
                    ),
                    f"{len(trainings)}/{len(self.results.datasets)}",
                    f"{self.results.cut_off_trainings(method=method)}",
                    f"{seconds:.0f}",
                    f"{parameters / 1000:.1f}",
                ]
            )
        return LatexTable(
            column_names=[
                "Method",
                "All",
                *(kind.capitalize() for kind in by_kind),
                "Learned",
                "Cut off",
                "Time (s)",
                "Parameters ($10^3$)",
            ],
            cells=cells,
        )

    def test_log_likelihoods(self) -> LatexTable:
        """
        :return: The test log-likelihood of every method on every dataset, the best of
            every dataset in bold.
        """
        best_ranks = self.results.ranks(
            datasets=self.results.datasets, methods=self.results.methods
        ).ranks
        cells = []
        for position, method in enumerate(self.results.methods):
            trainings = self.results.trainings_of_method(method=method)
            row = [self.method_labels()[position]]
            for dataset, ranks in zip(self.results.datasets, best_ranks):
                cell = trainings[dataset].to_latex() if dataset in trainings else ""
                is_best = ranks[position] == np.nanmin(ranks)
                row.append(rf"\boldmath{cell}" if is_best else cell)
            cells.append(row)
        return LatexTable(
            column_names=[
                "Method",
                *(name.replace("_", " ") for name in self.results.datasets),
            ],
            cells=cells,
        )

    def missing_values(self) -> LatexTable:
        """
        :return: For every method that learned from missing values the median over the
            datasets of the test log-likelihood lost against complete rows, per fraction
            of missing values.
        """
        partial = [
            case
            for case in self.results.repeated_trainings
            if case.missing_fraction > 0
        ]
        fractions = sorted({case.missing_fraction for case in partial})
        cells = []
        for label, method in zip(self.method_labels(), self.results.methods):
            complete = self.results.trainings_of_method(method=method)
            losses = {
                fraction: [
                    complete[case.dataset].test_log_likelihoods.mean()
                    - self.results.repeated_trainings[case].test_log_likelihoods.mean()
                    for case in partial
                    if case.method is method and case.missing_fraction == fraction
                ]
                for fraction in fractions
            }
            if any(losses.values()):
                cells.append(
                    [
                        label,
                        *(
                            self.median(values=values, digits=2)
                            for values in losses.values()
                        ),
                    ]
                )
        return LatexTable(
            column_names=["Method", *(rf"{100 * f:.0f}\,\%" for f in fractions)],
            cells=cells,
        )

    def query_speeds(self, *, setting: ComputationSetting) -> LatexTable:
        """
        :param setting: The setting the queries ran in.
        :return: The median over the datasets of the speed of every query, over all query
            sizes.
        """
        cells = []
        for label, method in zip(self.method_labels(), self.results.methods):
            case = QueryCase(method=method, setting=setting)
            cells.append(
                [
                    label,
                    self.median(
                        values=[
                            row.rows_per_second / 1000
                            for row in self.results.likelihood_speeds
                            if case.is_measured_in(configuration=row.configuration)
                        ],
                        digits=1,
                    ),
                    self.median(
                        values=[
                            row.samples_per_second / 1000
                            for row in self.results.sampling_speeds
                            if case.is_measured_in(configuration=row.configuration)
                        ],
                        digits=1,
                    ),
                    self.median(
                        values=[
                            row.conditioning_time.to(unit=Unit.MILLISECONDS).mean
                            for row in self.results.conditioning_speeds
                            if case.is_measured_in(configuration=row.configuration)
                        ],
                        digits=1,
                    ),
                    self.median(
                        values=[
                            row.truncation_time.to(unit=Unit.MILLISECONDS).mean
                            for row in self.results.truncation_speeds
                            if case.is_measured_in(configuration=row.configuration)
                        ],
                        digits=1,
                    ),
                ]
            )
        return LatexTable(
            column_names=[
                "Method",
                "Likelihood ($10^3$/s)",
                "Sampling ($10^3$/s)",
                "Conditioning (ms)",
                "Truncation (ms)",
            ],
            cells=cells,
        )

    def capabilities(self) -> LatexTable:
        """
        :return: For every method and query on how many of the measured datasets the
            chosen circuit answers the query exactly.
        """
        cells = []
        for label, method in zip(self.method_labels(), self.results.methods):
            # a dataset whose queries were measured again counts once
            measured = {
                result.configuration.dataset: result.exact_queries
                for result in self.results.exact_queries
                if result.configuration.learning_method is method
            }.values()
            cells.append(
                [
                    label,
                    *(
                        (
                            f"{sum(query in exact for exact in measured)}/{len(measured)}"
                            if measured
                            else ""
                        )
                        for query in Query
                    ),
                ]
            )
        return LatexTable(
            column_names=["Method", *(query.capitalize() for query in Query)],
            cells=cells,
        )

    @staticmethod
    def median(*, values: list[float], digits: int) -> str:
        """
        :param values: Measured values.
        :param digits: The number of decimals.
        :return: The text of their median, empty without values.
        """
        return f"{np.median(values):,.{digits}f}" if values else ""


@dataclass(kw_only=True)
class QueryCase:
    """
    A method whose circuits are queried in a setting.
    """

    method: LearningMethod
    """
    The method.
    """

    setting: ComputationSetting
    """
    The setting of the queries.
    """

    def is_measured_in(self, *, configuration: BenchmarkConfiguration) -> bool:
        """
        :param configuration: The configuration of a measured row.
        :return: Whether the row measures the method in the setting.
        """
        return configuration == BenchmarkConfiguration.from_setting(
            learning_method=self.method,
            dataset=configuration.dataset,
            setting=self.setting,
            seed_sequence=configuration.seed_sequence,
        )
