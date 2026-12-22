"""
The comparison of learning methods by their ranks over the datasets of the benchmark.
"""

from __future__ import annotations

# %% imports
from dataclasses import dataclass

import numpy as np
import numpy.typing as npt
import scipy.stats
from typing_extensions import Self

from experiments.circuit_learning.methods import LearningMethod

# %% ranks


@dataclass(kw_only=True)
class RankComparison:
    """
    The comparison of methods by the Friedman and the Nemenyi test, as
    :cite:`demsar2006statistical` recommends for several methods on several datasets.
    """

    methods: list[LearningMethod]
    """
    The methods.
    """

    ranks: npt.NDArray[np.float64]
    """
    The rank of every method on every dataset, one for the best and not a number without
    a measurement, shape (#datasets, #methods).
    """

    significance_level: float = 0.05
    """
    The probability of finding any difference among equal methods.
    """

    @classmethod
    def from_qualities(
        cls,
        *,
        methods: list[LearningMethod],
        qualities: list[dict[LearningMethod, tuple[float, float]]],
    ) -> Self:
        """
        :param methods: The methods.
        :param qualities: For every dataset the quality of the measured methods, compared
            in lexicographic order, larger is better.
        :return: The ranks among the measured methods of every dataset, those of equal
            quality averaged.
        """
        ranks = np.full((len(qualities), len(methods)), np.nan)
        for row, of_dataset in enumerate(qualities):
            for column, method in enumerate(methods):
                if method not in of_dataset:
                    continue
                own = of_dataset[method]
                better = sum(other > own for other in of_dataset.values())
                equal = sum(other == own for other in of_dataset.values())
                ranks[row, column] = better + (equal + 1) / 2
        return cls(methods=methods, ranks=ranks)

    @property
    def mean_ranks(self) -> npt.NDArray[np.float64]:
        """
        :return: The mean rank of every method over the datasets it was measured on, not
            a number without any.
        """
        is_measured = ~np.isnan(self.ranks)
        with np.errstate(invalid="ignore"):
            return np.nansum(self.ranks, axis=0) / is_measured.sum(axis=0)

    @property
    def friedman_p_value(self) -> float:
        """
        :return: The p-value of the hypothesis that all methods rank equally, by the F
            distribution of Iman and Davenport.
        """
        datasets, methods = self.ranks.shape
        chi_square = 12 * datasets / (methods * (methods + 1)) * np.sum(
            self.mean_ranks**2
        ) - 3 * datasets * (methods + 1)
        statistic = (
            (datasets - 1) * chi_square / (datasets * (methods - 1) - chi_square)
        )
        return float(
            scipy.stats.f.sf(statistic, methods - 1, (methods - 1) * (datasets - 1))
        )

    @property
    def critical_difference(self) -> float:
        """
        :return: The difference of mean ranks from which on the Nemenyi test finds two
            methods different.
        """
        datasets, methods = self.ranks.shape
        quantile = scipy.stats.studentized_range.ppf(
            1 - self.significance_level, methods, np.inf
        ) / np.sqrt(2)
        return float(quantile * np.sqrt(methods * (methods + 1) / (6 * datasets)))

    def undecided_groups(self) -> list[list[LearningMethod]]:
        """
        :return: The largest groups of at least two methods, best first, in which no two
            differ by the critical difference.
        """
        order = np.argsort(self.mean_ranks, kind="stable")
        sorted_ranks = self.mean_ranks[order]
        ends = np.searchsorted(sorted_ranks, sorted_ranks + self.critical_difference)
        return [
            [self.methods[position] for position in order[start:end]]
            for start, end in enumerate(ends)
            if end - start > 1 and (start == 0 or end > ends[start - 1])
        ]
