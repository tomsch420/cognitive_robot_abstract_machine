"""Fit fixed-seed joint probability trees and print the leaves' rows and every split's gain."""

import hashlib
from enum import Enum

import numpy as np
import pandas as pd

import krrood.probabilistic_models.learning.structure.jpt.jpt as jpt_module
from krrood.probabilistic_models.learning.structure.jpt.variables import (
    infer_variables_from_dataframe,
)


class Letter(Enum):
    A = 0
    B = 1
    C = 2
    D = 3

    def __hash__(self):
        return hash(self.value)


gains = []
Original = jpt_module.Impurity


class RecordingImpurity:
    def __init__(self, **kw):
        self._impurity = Original(**kw)

    def compute_best_split(self, start, end):
        gain = self._impurity.compute_best_split(start, end)
        gains.append((start, end, gain.hex(), self._impurity.best_split_pos))
        return gain

    def __getattr__(self, name):
        return getattr(self._impurity, name)


jpt_module.Impurity = RecordingImpurity

rng = np.random.default_rng(7)
letters = list(Letter)
n = 3000
cluster = rng.integers(0, 3, n)
data = pd.DataFrame(
    {
        "a": rng.normal(cluster * 3, 1, n),
        "b": (rng.integers(0, 5, n) + cluster).astype(int),
        "c": [letters[i] for i in (cluster + rng.integers(0, 2, n)) % 4],
        "d": rng.normal(0, 1, n).round(1),
        "e": [letters[i] for i in rng.integers(0, 2, n)],
    }
)
for minimum in [0.1, 0.01, 2]:
    gains.clear()
    tree = jpt_module.JointProbabilityTree(
        annotated_variables=infer_variables_from_dataframe(data),
        minimum_samples_per_leaf=minimum,
        keep_sample_indices=True,
    )
    tree.fit(data)
    leaves = hashlib.sha256()
    for leaf in tree.root.subcircuits:
        leaves.update(np.sort(np.asarray(leaf.sample_indices)).astype(np.int64).tobytes() + b"|")
    split_record = hashlib.sha256(repr(gains).encode()).hexdigest()
    print(f"minimum={minimum} leaves={len(tree.root.subcircuits)} leaf_rows={leaves.hexdigest()} splits={split_record}")
