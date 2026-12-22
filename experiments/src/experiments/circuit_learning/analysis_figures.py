"""
The figures of the survey of circuit learning methods, and the command that writes all
its tables and figures as files a LaTeX manuscript includes.
"""

from __future__ import annotations

# %% imports
import argparse
from dataclasses import dataclass
from enum import StrEnum
from pathlib import Path

import numpy as np
from matplotlib.axes import Axes
from matplotlib.figure import Figure
from typing_extensions import Self

from experiments.circuit_learning.analysis import SurveyResults, SurveyTables
from experiments.circuit_learning.database import BenchmarkDatabase
from experiments.circuit_learning.methods import (
    BenchmarkMethods,
    EnsembleOfLearnedCircuits,
    LearningMethod,
    RandomTensorizedSumProductNetworkLearning,
)
from experiments.circuit_learning.settings import ComputationSetting

# %% names


class AnalysisFile(StrEnum):
    """
    The files of an analysis.
    """

    SUMMARY = "summary.tex"
    TEST_LOG_LIKELIHOODS = "test_log_likelihoods.tex"
    MISSING_VALUES = "missing_values.tex"
    QUERY_SPEEDS = "query_speeds.tex"
    CAPABILITIES = "capabilities.tex"
    CRITICAL_DIFFERENCE = "critical_difference.pdf"
    TRAINING_COST = "training_cost.pdf"


class InkColor(StrEnum):
    """
    The colors of what a figure draws besides its marks.
    """

    TEXT = "#1f1f1f"
    RECESSIVE = "#8a8a8a"


class MethodFamily(StrEnum):
    """
    Where the structure of the circuits of a method comes from.
    """

    RANDOM_STRUCTURE = "random structure"
    LEARNED_STRUCTURE = "learned structure"
    ENSEMBLE = "ensemble"

    @classmethod
    def from_method(cls, *, name: LearningMethod) -> Self:
        """
        :param name: The name of a method.
        :return: The family of the method.
        """
        method = BenchmarkMethods().find(name=name)
        if isinstance(method, EnsembleOfLearnedCircuits):
            return cls.ENSEMBLE
        if isinstance(method, RandomTensorizedSumProductNetworkLearning):
            return cls.RANDOM_STRUCTURE
        return cls.LEARNED_STRUCTURE

    @property
    def color(self) -> str:
        """
        :return: The color of the marks of the family, told apart from the others with a
            color vision deficiency as well.
        """
        return {
            MethodFamily.RANDOM_STRUCTURE: "#257de0",
            MethodFamily.LEARNED_STRUCTURE: "#f47230",
            MethodFamily.ENSEMBLE: "#00b894",
        }[self]

    @property
    def marker(self) -> str:
        """
        :return: The matplotlib marker of the family.
        """
        return {
            MethodFamily.RANDOM_STRUCTURE: "o",
            MethodFamily.LEARNED_STRUCTURE: "s",
            MethodFamily.ENSEMBLE: "^",
        }[self]


# %% figures


@dataclass(kw_only=True)
class SurveyFigures:
    """
    The figures of the survey, sized for the text width of a two column page.
    """

    results: SurveyResults
    """
    The results of the survey.
    """

    width: float = 7.0
    """
    The width of a figure in inches.
    """

    font_size: float = 7.0
    """
    The size of the text in points.
    """

    def critical_difference(self) -> Figure:
        """
        :return: The mean ranks of the methods that learned a circuit on every dataset,
            one line per method, and a bar over every group of methods that the Nemenyi
            test does not tell apart.
        """
        comparison = self.results.ranks(
            datasets=self.results.datasets,
            methods=self.results.methods_ranked_on_every_dataset,
        )
        order = np.argsort(comparison.mean_ranks, kind="stable")
        figure = Figure(
            figsize=(self.width, 0.6 + 0.14 * len(order)), layout="constrained"
        )
        axes = figure.subplots()
        lines = {}
        for line, position in enumerate(order):
            method = comparison.methods[position]
            lines[method] = line
            family = MethodFamily.from_method(name=method)
            axes.plot(
                comparison.mean_ranks[position],
                line,
                marker=family.marker,
                color=family.color,
                markersize=5,
            )
        for offset, group in enumerate(comparison.undecided_groups()):
            axes.plot(
                [len(order) + 1 + 0.6 * offset] * 2,
                [lines[group[0]], lines[group[-1]]],
                color=InkColor.TEXT,
                linewidth=2,
                solid_capstyle="round",
            )
        axes.set_yticks(
            range(len(order)), [str(comparison.methods[position]) for position in order]
        )
        axes.invert_yaxis()
        axes.set_xlabel(
            "mean rank, critical difference "
            f"{comparison.critical_difference:.1f} at the level "
            f"{comparison.significance_level}"
        )
        self.finish(axes=axes)
        return figure

    def training_cost(self) -> Figure:
        """
        :return: The mean rank of every method against the geometric mean of its training
            times over the datasets, every mark labeled with the number the method has in
            the summary table.
        """
        figure = Figure(figsize=(self.width, 3.0), layout="constrained")
        axes = figure.subplots()
        comparison = self.results.ranks(
            datasets=self.results.datasets, methods=self.results.methods
        )
        for number, (method, rank) in enumerate(
            zip(comparison.methods, comparison.mean_ranks), start=1
        ):
            family = MethodFamily.from_method(name=method)
            seconds = np.exp(
                np.mean(
                    [
                        np.log(training.training_seconds)
                        for training in self.results.trainings_of_method(
                            method=method
                        ).values()
                    ]
                )
            )
            axes.plot(
                seconds,
                rank,
                marker=family.marker,
                color=family.color,
                markersize=6,
                markeredgecolor="white",
                linestyle="none",
            )
            axes.annotate(
                str(number),
                (seconds, rank),
                xytext=(4, 3),
                textcoords="offset points",
                fontsize=self.font_size,
                color=InkColor.TEXT,
            )
        axes.set_xscale("log")
        axes.invert_yaxis()
        axes.set_xlabel("training time in seconds, geometric mean over the datasets")
        axes.set_ylabel("mean rank, best on top")
        self.finish(axes=axes)
        return figure

    def finish(self, *, axes: Axes) -> None:
        """
        Add the legend of the families and keep the axes in the background.

        :param axes: The axes of a figure whose marks are drawn.
        """
        for family in MethodFamily:
            axes.plot(
                [],
                [],
                marker=family.marker,
                color=family.color,
                linestyle="none",
                label=str(family),
            )
        axes.legend(
            loc="lower center",
            bbox_to_anchor=(0.5, 1.0),
            ncols=len(MethodFamily),
            frameon=False,
            fontsize=self.font_size,
        )
        axes.grid(color=InkColor.RECESSIVE, alpha=0.25, linewidth=0.5)
        axes.spines[["top", "right"]].set_visible(False)
        axes.spines[["left", "bottom"]].set_color(InkColor.RECESSIVE)
        axes.tick_params(
            labelsize=self.font_size,
            color=InkColor.RECESSIVE,
            labelcolor=InkColor.TEXT,
        )
        axes.xaxis.label.set_size(self.font_size)
        axes.yaxis.label.set_size(self.font_size)


# %% output


@dataclass(kw_only=True)
class SurveyAnalysis:
    """
    Writes the tables and figures of the survey.
    """

    results: SurveyResults
    """
    The results of the survey.
    """

    query_setting: ComputationSetting
    """
    The setting whose query speeds are presented.
    """

    def write(self, *, directory: Path) -> None:
        """
        :param directory: The directory of the files, created if needed.
        """
        directory.mkdir(parents=True, exist_ok=True)
        tables = SurveyTables(results=self.results)
        for file, table in {
            AnalysisFile.SUMMARY: tables.summary(),
            AnalysisFile.TEST_LOG_LIKELIHOODS: tables.test_log_likelihoods(),
            AnalysisFile.MISSING_VALUES: tables.missing_values(),
            AnalysisFile.QUERY_SPEEDS: tables.query_speeds(setting=self.query_setting),
            AnalysisFile.CAPABILITIES: tables.capabilities(),
        }.items():
            (directory / file).write_text(table.render())
        figures = SurveyFigures(results=self.results)
        for file, figure in {
            AnalysisFile.CRITICAL_DIFFERENCE: figures.critical_difference(),
            AnalysisFile.TRAINING_COST: figures.training_cost(),
        }.items():
            figure.savefig(directory / file)


def main() -> None:
    """
    Parse the command line and write the analysis of a benchmark.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--database", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    arguments = parser.parse_args()
    SurveyAnalysis(
        results=SurveyResults.from_database(
            database=BenchmarkDatabase(path=arguments.database)
        ),
        query_setting=ComputationSetting.host(),
    ).write(directory=arguments.output)


if __name__ == "__main__":
    main()
