"""
The symbolic columns of a frame of training rows.
"""

from __future__ import annotations

# %% imports
from dataclasses import dataclass

import numpy as np
import numpy.typing as npt
import pandas as pd
from krrood.random_events.variable import Symbolic

# %% symbolic columns


@dataclass(kw_only=True)
class SymbolicColumn:
    """
    A column whose values are elements of the domain of a symbolic variable.
    """

    variable: Symbolic
    """
    The variable.
    """

    values: pd.Series
    """
    The value of every row.
    """

    def element_indices(self) -> npt.NDArray[np.int64]:
        """
        :return: The position of every row's value among the elements of the domain.
        :raises KeyError: If a value is not in the domain.
        """
        value_indices, distinct_values = pd.factorize(
            self.values, use_na_sentinel=False
        )
        domain_indices = self.variable.domain.element_indices
        return np.array(
            [domain_indices[value] for value in distinct_values], dtype=np.int64
        )[value_indices]
