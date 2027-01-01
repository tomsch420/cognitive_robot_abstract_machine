"""
Tests of the tables, ranks and figures of the survey of circuit learning methods.
"""

from __future__ import annotations

# %% imports
from datetime import timedelta
from pathlib import Path

import numpy as np
import pytest

from experiments.circuit_learning.analysis import (
    RepeatedTraining,
    SurveyResults,
    SurveyTables,
    TrainingCase,
)
from experiments.circuit_learning.analysis_figures import (
    AnalysisFile,
    MethodFamily,
    SurveyAnalysis,
)
from experiments.circuit_learning.datasets import DatasetKind, DatasetName
from experiments.circuit_learning.methods import (
    BenchmarkMethods,
    LearningMethod,
    LikelihoodQuality,
    ValidationScore,
)
from experiments.circuit_learning.ranks import RankComparison
from experiments.circuit_learning.records import BenchmarkRun, RunKind, RunRecord
from experiments.circuit_learning.rows import (
    BenchmarkConfiguration,
    ExactQueriesResult,
    LikelihoodSpeedResult,
    Query,
    TrainingResult,
)
from experiments.circuit_learning.settings import ComputationSetting
from experiments.experiment_definitions import RunStatus
from krrood.probabilistic_models.seed_sequence import ComparableSeedSequence

# %% measured rows


def configuration_of(*, run: BenchmarkRun) -> BenchmarkConfiguration:
    """
    :param run: A run.
    :return: The configuration its rows are stored with.
    """
    return BenchmarkConfiguration.from_setting(
        learning_method=run.method,
        dataset=run.dataset,
        setting=run.setting,
        seed_sequence=ComparableSeedSequence(entropy=(run.seed,)),
    )


def training_result(
    *,
    run: BenchmarkRun,
    test: float,
    validation: float = 0.0,
    fraction_without_support: float = 0.0,
    reached_time_limit: bool = False,
    converged: bool | None = None,
) -> TrainingResult:
    """
    :param run: The run that learned the circuit.
    :param test: The mean test log-likelihood.
    :param validation: The mean validation log-likelihood.
    :param fraction_without_support: The fraction of test rows of likelihood zero.
    :param reached_time_limit: Whether it took all its training time.
    :param converged: Whether its iterations converged.
    :return: The measured training.
    """
    return TrainingResult(
        run=run,
        configuration=configuration_of(run=run),
        configured_method=BenchmarkMethods().find(name=run.method),
        history=None,
        validation_score=ValidationScore(
            possible_rows=10,
            evaluated_rows=10,
            mean_log_likelihood_of_possible_rows=validation,
        ),
        training_duration=timedelta(seconds=10),
        reached_time_limit=reached_time_limit,
        epochs_until_convergence=None,
        average_epoch_duration=None,
        converged=converged,
        peak_memory_bytes=0,
        number_of_parameters=2000,
        number_of_edges=0,
        average_train_log_likelihood=test,
        average_test_log_likelihood=test,
        fraction_of_test_rows_without_support=fraction_without_support,
        average_test_log_likelihood_of_supported_rows=test,
    )


def run_of(
    *,
    dataset: DatasetName,
    method: LearningMethod,
    kind: RunKind = RunKind.SEARCH,
    seed: int = 69,
    configuration: int | None = None,
    missing_fraction: float = 0.0,
) -> BenchmarkRun:
    """
    :return: The run in the host setting.
    """
    return BenchmarkRun(
        kind=kind,
        dataset=dataset,
        method=method,
        setting=ComputationSetting.host(),
        seed=seed,
        configuration=configuration,
        missing_fraction=missing_fraction,
    )


@pytest.fixture
def results() -> SurveyResults:
    """
    :return: LearnSPN with two configurations, a second seed and missing values on a
        binary and a continuous dataset, Strudel with one configuration on both, and a
        joint probability tree on the binary one, which misses the support of some rows.
    """
    trainings = []
    for dataset in (DatasetName.NLTCS, DatasetName.POWER):
        learn, strudel = (
            LearningMethod.LEARN_SUM_PRODUCT_NETWORK,
            LearningMethod.STRUDEL,
        )
        trainings += [
            training_result(
                run=run_of(dataset=dataset, method=learn, configuration=0),
                test=-1.0,
                validation=-9.0,
            ),
            training_result(
                run=run_of(dataset=dataset, method=learn, configuration=1),
                test=-6.0,
                validation=-5.0,
            ),
            training_result(
                run=run_of(
                    dataset=dataset, method=learn, kind=RunKind.TRAINING, seed=70
                ),
                test=-8.0,
            ),
            training_result(
                run=run_of(
                    dataset=dataset,
                    method=learn,
                    kind=RunKind.TRAINING,
                    missing_fraction=0.25,
                ),
                test=-9.5,
            ),
            training_result(
                run=run_of(dataset=dataset, method=strudel, configuration=0), test=-10.0
            ),
        ]
    tree = run_of(
        dataset=DatasetName.NLTCS,
        method=LearningMethod.JOINT_PROBABILITY_TREE,
        configuration=0,
    )
    trainings.append(training_result(run=tree, test=-0.5, fraction_without_support=0.1))
    configuration = configuration_of(run=tree)
    return SurveyResults(
        trainings=trainings,
        exact_queries=[
            ExactQueriesResult(
                configuration=configuration,
                exact_queries=[Query.MARGINAL, Query.MOST_LIKELY_ASSIGNMENT],
            )
        ],
        likelihood_speeds=[
            LikelihoodSpeedResult(
                configuration=configuration,
                first_call_duration=timedelta(seconds=1),
                rows_per_second=rows_per_second,
            )
            for rows_per_second in (1000.0, 3000.0)
        ],
    )


# %% protocol


def test_only_the_chosen_configuration_and_its_seeds_are_averaged(results):
    """
    The configuration chosen by validation and its second seed are averaged, not the
    configuration that fits the test rows better.
    """
    training = results.repeated_trainings[
        TrainingCase(
            dataset=DatasetName.NLTCS, method=LearningMethod.LEARN_SUM_PRODUCT_NETWORK
        )
    ]

    assert sorted(training.test_log_likelihoods) == [-8.0, -6.0]


def test_a_run_measured_again_counts_once(results):
    """
    A run that an interrupted benchmark measured but did not record is measured again
    after the restart, and adds neither a seed nor a dataset with exact queries.
    """
    repeated = SurveyResults(
        trainings=results.trainings * 2, exact_queries=results.exact_queries * 2
    )

    assert {
        case: len(training.results)
        for case, training in repeated.repeated_trainings.items()
    } == {
        case: len(training.results)
        for case, training in results.repeated_trainings.items()
    }
    assert (
        SurveyTables(results=repeated).capabilities().cells
        == SurveyTables(results=results).capabilities().cells
    )


def test_a_method_without_support_for_some_rows_ranks_last(results):
    """
    A likelihood of zero for some test rows counts more than a high mean of the others.
    """
    comparison = results.ranks(datasets=[DatasetName.NLTCS], methods=results.methods)

    assert dict(zip(comparison.methods, comparison.ranks[0])) == {
        LearningMethod.LEARN_SUM_PRODUCT_NETWORK: 1.0,
        LearningMethod.STRUDEL: 2.0,
        LearningMethod.JOINT_PROBABILITY_TREE: 3.0,
    }


def test_a_tolerated_fraction_without_support_does_not_change_the_quality():
    """
    A method that rules out at most a thousandth of the test rows is compared by its
    log-likelihood.
    """
    qualities = [
        RepeatedTraining(
            results=[
                training_result(
                    run=run_of(
                        dataset=DatasetName.NLTCS,
                        method=LearningMethod.JOINT_PROBABILITY_TREE,
                    ),
                    test=-1.0,
                    fraction_without_support=fraction,
                )
            ]
        ).quality
        for fraction in (0.0, 0.001, 0.002)
    ]

    assert qualities[0] == qualities[1]
    assert qualities[2] < qualities[1]


def test_trainings_a_limit_ended_are_counted_once():
    """
    A training counts as cut off if it took all its time, did not converge or was
    stopped without a circuit, but not if it stopped by itself.
    """
    method = LearningMethod.HIDDEN_CHOW_LIU_TREE
    [out_of_time, not_converged, converged, stopped] = [
        run_of(dataset=DatasetName.NLTCS, method=method, configuration=configuration)
        for configuration in range(4)
    ]
    results = SurveyResults(
        trainings=[
            training_result(
                run=out_of_time, test=-1.0, reached_time_limit=True, converged=False
            ),
            training_result(run=not_converged, test=-1.0, converged=False),
            training_result(run=converged, test=-1.0, converged=True),
        ],
        run_records=[
            RunRecord(run=stopped, status=RunStatus.TIMED_OUT, duration=timedelta())
        ],
    )

    assert results.cut_off_trainings(method=method) == 3


def test_methods_beyond_the_limits_share_the_last_rank(results):
    """
    A method whose search ran out of time on a dataset ranks last there, and so has a
    rank on every dataset.
    """
    tree = LearningMethod.JOINT_PROBABILITY_TREE
    limited = SurveyResults(
        trainings=results.trainings,
        run_records=[
            RunRecord(
                run=run_of(dataset=DatasetName.POWER, method=tree, configuration=0),
                status=RunStatus.TIMED_OUT,
                duration=timedelta(),
            )
        ],
    )

    comparison = limited.ranks(datasets=[DatasetName.POWER], methods=limited.methods)

    assert dict(zip(comparison.methods, comparison.ranks[0]))[tree] == len(
        limited.methods
    )
    assert set(limited.methods_ranked_on_every_dataset) == set(limited.methods)


def test_the_critical_difference_leaves_out_methods_with_missing_datasets(results):
    """
    A method that learned no circuit on some dataset has no rank on every dataset.
    """
    assert set(results.methods_ranked_on_every_dataset) == {
        LearningMethod.LEARN_SUM_PRODUCT_NETWORK,
        LearningMethod.STRUDEL,
    }


def test_datasets_are_grouped_by_kind(results):
    """
    Each dataset is found under the kind of its source.
    """
    assert results.datasets_by_kind() == {
        DatasetKind.BINARY: [DatasetName.NLTCS],
        DatasetKind.CONTINUOUS: [DatasetName.POWER],
    }


# %% ranks


@pytest.fixture
def comparison_of_the_paper() -> RankComparison:
    """
    :return: Ranks of four methods on fourteen datasets whose means are those of table 6
        of :cite:`demsar2006statistical`.
    """
    mean_ranks = np.array([3.143, 2.000, 2.893, 1.964])
    return RankComparison(
        methods=list(LearningMethod)[:4], ranks=np.tile(mean_ranks, (14, 1))
    )


def test_the_critical_difference_is_that_of_the_paper(comparison_of_the_paper):
    """
    The paper gives 1.25 at the level 0.05 and 1.12 at the level 0.10.
    """
    assert comparison_of_the_paper.critical_difference == pytest.approx(1.25, abs=0.005)
    comparison_of_the_paper.significance_level = 0.1
    assert comparison_of_the_paper.critical_difference == pytest.approx(1.12, abs=0.005)


def test_the_friedman_test_is_that_of_the_paper(comparison_of_the_paper):
    """
    The statistic of the paper, 3.69 with 3 and 39 degrees of freedom, has this p-value.
    """
    assert comparison_of_the_paper.friedman_p_value == pytest.approx(0.0197, abs=0.0005)


def test_equal_qualities_share_their_mean_rank():
    """
    Two methods tied for the first place both rank 1.5, and an unmeasured one has none.
    """
    first, second, third, unmeasured = list(LearningMethod)[:4]
    better, worse = (
        LikelihoodQuality(
            fraction_of_possible_rows=1.0, mean_log_likelihood_of_possible_rows=mean
        )
        for mean in (2.0, 1.0)
    )
    comparison = RankComparison.from_qualities(
        methods=[first, second, third, unmeasured],
        qualities=[{first: better, second: better, third: worse}],
    )

    np.testing.assert_array_equal(comparison.ranks, [[1.5, 1.5, 3.0, np.nan]])


def test_undecided_groups_are_the_largest_within_the_critical_difference():
    """
    With a critical difference of 1.25, ranks 1, 2, 3 and 4 form the overlapping pairs
    of neighbours and no group contained in another.
    """
    methods = list(LearningMethod)[:4]
    comparison = RankComparison(
        methods=methods, ranks=np.tile([1.0, 2.0, 3.0, 4.0], (14, 1))
    )

    assert comparison.undecided_groups() == [methods[0:2], methods[1:3], methods[2:4]]


# %% tables


def test_the_test_log_likelihoods_have_their_spread_over_the_seeds(results):
    """
    A cell holds the mean and standard deviation, bold for the best method of a dataset,
    marked where rows lack support, and empty without a circuit.
    """
    cells = {
        row[0]: row[1:]
        for row in SurveyTables(results=results).test_log_likelihoods().cells
    }
    [learn, strudel, tree] = [
        next(label for label in cells if label.endswith(name))
        for name in (
            LearningMethod.LEARN_SUM_PRODUCT_NETWORK,
            LearningMethod.STRUDEL,
            LearningMethod.JOINT_PROBABILITY_TREE,
        )
    ]

    assert cells[learn] == [r"\boldmath$-7.00\pm 1.41$"] * 2
    assert cells[strudel] == ["$-10.00$"] * 2
    assert cells[tree] == ["$-0.50^{*}$", ""]


def test_missing_values_are_compared_with_complete_rows(results):
    """
    The table lists only the method trained on missing values, with what it lost.
    """
    [row] = SurveyTables(results=results).missing_values().cells

    assert row[1:] == ["2.50"]


def test_queries_are_presented_in_one_setting(results):
    """
    The speed is the median of the rows in the setting; no other setting has any.
    """
    tables = SurveyTables(results=results)
    position = results.methods.index(LearningMethod.JOINT_PROBABILITY_TREE)

    measured = tables.query_speeds(setting=ComputationSetting.host()).cells[position]
    unmeasured = tables.query_speeds(setting=ComputationSetting.reference()).cells[
        position
    ]

    assert measured[1:] == ["2.0", "", "", ""]
    assert unmeasured[1:] == [""] * 4


def test_capabilities_count_the_datasets_with_an_exact_answer(results):
    """
    An exact query is counted on the one measured dataset, any other is not.
    """
    position = results.methods.index(LearningMethod.JOINT_PROBABILITY_TREE)

    row = SurveyTables(results=results).capabilities().cells[position]

    assert dict(zip(Query, row[1:])) == {
        query: (
            "1/1" if query in (Query.MARGINAL, Query.MOST_LIKELY_ASSIGNMENT) else "0/1"
        )
        for query in Query
    }


# %% files


def test_every_method_has_a_family():
    """
    The families separate random structures, learned ones and ensembles.
    """
    assert (
        MethodFamily.from_method(
            name=LearningMethod.RANDOM_TENSORIZED_SUM_PRODUCT_NETWORK_ANEMONE
        )
        is MethodFamily.RANDOM_STRUCTURE
    )
    assert (
        MethodFamily.from_method(name=LearningMethod.HIDDEN_CHOW_LIU_TREE)
        is MethodFamily.LEARNED_STRUCTURE
    )
    assert (
        MethodFamily.from_method(name=LearningMethod.STRUDEL_BAGGING)
        is MethodFamily.ENSEMBLE
    )


def test_the_analysis_writes_every_file(tmp_path: Path, results):
    """
    All tables and figures are written, none of them empty.
    """
    SurveyAnalysis(results=results, query_setting=ComputationSetting.host()).write(
        directory=tmp_path
    )

    assert {path.name for path in tmp_path.iterdir()} == set(AnalysisFile)
    assert all(path.stat().st_size > 0 for path in tmp_path.iterdir())
