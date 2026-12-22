"""
Bayesian learning of sum-product networks :cite:`trapp2019bayesian`: the scopes, the
weights and the input distributions of a tree of regions are drawn together from their
posterior by Gibbs sampling, and the drawn circuits are averaged.
"""

from __future__ import annotations

# %% imports
import time
from dataclasses import dataclass, field
from datetime import timedelta

import numpy as np
from scipy.sparse import csr_array
from sortedcontainers import SortedSet

from krrood.probabilistic_models.learning.structure.bayesian_sum_product_network.input_models import (
    InputModels,
)
from krrood.probabilistic_models.learning.structure.bayesian_sum_product_network.region_tree import (
    InputRegion,
    MixtureRegion,
    TreePartition,
    TreeRegion,
    UnitAssignment,
)
from krrood.probabilistic_models.learning.structure.training_rows import RowSample
from krrood.probabilistic_models.probabilistic_circuit.tensorized.array_types import (
    HostSampleArray,
)
from krrood.probabilistic_models.probabilistic_circuit.tensorized.layered_probabilistic_circuit import (
    LayeredProbabilisticCircuit,
)
from krrood.probabilistic_models.seed_sequence import DependsOnSeedSequence

# %% schedule


@dataclass(kw_only=True)
class SamplingSchedule:
    """
    How many sweeps the sampler makes and which of its states are kept.
    """

    burn_in_sweeps: int = 5000
    """
    The sweeps before the first state may be kept.
    """

    sampling_sweeps: int = 10000
    """
    The sweeps after :attr:`burn_in_sweeps`.
    """

    number_of_samples: int = 20
    """
    The number of states kept, evenly spread over :attr:`sampling_sweeps`.
    """

    maximum_duration: timedelta | None = None
    """
    The time the sweeps may take, unlimited if ``None``.

    A limit that all sweeps do not fit in is divided between burn-in and sampling as the
    sweeps are.
    """

    def sampling_progress(self, *, sweeps: int, elapsed: timedelta) -> float:
        """
        :param sweeps: The number of finished sweeps.
        :param elapsed: The time they took.
        :return: The finished share of the sampling after the burn-in, by sweeps or by
            time, whichever is further; negative during the burn-in.
        """
        all_sweeps = self.burn_in_sweeps + self.sampling_sweeps
        finished = sweeps / all_sweeps
        if self.maximum_duration is not None:
            finished = max(finished, elapsed / self.maximum_duration)
        burn_in = self.burn_in_sweeps / all_sweeps
        return (finished - burn_in) / (1 - burn_in)


# %% learning


@dataclass(kw_only=True)
class BayesianSumProductNetwork(DependsOnSeedSequence):
    """
    Averages sum-product networks drawn from the posterior over their scopes and
    parameters, all with the same tree of regions and partitions.

    Missing values are integrated out.
    """

    variables: SortedSet
    """
    The variables, one per column of the rows.
    """

    depth: int = 1
    """
    The number of partitions between the root region and an input region.
    """

    partitions_per_region: int = 2
    """
    The number of partitions of every region that is not an input region.
    """

    regions_per_partition: int = 2
    """
    The number of child regions of every partition.
    """

    sum_units: int = 4
    """
    The number of sum units of every region between the root and the input regions.
    """

    input_units: int = 10
    """
    The number of units of every input region.
    """

    weight_concentration: float = 1.0
    """
    The concentration of the Dirichlet prior of the weights of a sum unit.
    """

    scope_concentration: float = 10.0
    """
    The concentration of the Dirichlet prior of the share of variables that a partition
    gives each of its regions.
    """

    schedule: SamplingSchedule = field(default_factory=SamplingSchedule)
    """
    The sweeps of the sampler and the states it keeps.
    """

    row_sample: RowSample = field(default_factory=RowSample)
    """
    The rows the posterior is conditioned on.
    """

    rows_per_chunk: int = 8192
    """
    The number of rows whose latent variables are drawn at once.
    """

    def build_circuit(self, *, data: HostSampleArray) -> LayeredProbabilisticCircuit:
        """
        :param data: The training rows, not a number where a value is missing.
        :return: The equally weighted mixture of the circuits kept.
        :raises UnsupportedStructureVariableError: If a variable is neither continuous
            nor symbolic.
        """
        started = time.monotonic()
        random_number_generator = self.seed_sequence.random_number_generator()
        rows = self.row_sample.drawn(
            rows=np.arange(len(data)), random_number_generator=random_number_generator
        )
        input_models = InputModels.from_data(variables=self.variables, data=data[rows])
        features = input_models.features(data=data[rows])
        chunks = [
            features[start : start + self.rows_per_chunk]
            for start in range(0, len(rows), self.rows_per_chunk)
        ]
        root = self.draw_prior_state(
            input_models=input_models, random_number_generator=random_number_generator
        )
        samples: list[LayeredProbabilisticCircuit] = []
        sweeps, progress = 0, -1.0
        while progress < 1:
            self.sweep(
                root=root,
                chunks=chunks,
                random_number_generator=random_number_generator,
            )
            sweeps += 1
            progress = self.schedule.sampling_progress(
                sweeps=sweeps, elapsed=timedelta(seconds=time.monotonic() - started)
            )
            if progress >= (len(samples) + 1) / self.schedule.number_of_samples:
                samples.append(
                    LayeredProbabilisticCircuit(
                        variables=self.variables, root=root.to_layer()
                    )
                )
        return LayeredProbabilisticCircuit.mixture_of(
            components=samples, log_weights=np.full(len(samples), -np.log(len(samples)))
        )

    def draw_prior_state(
        self,
        *,
        input_models: InputModels,
        random_number_generator: np.random.Generator,
    ) -> MixtureRegion:
        """
        :param input_models: The models of the input distributions.
        :param random_number_generator: The source of the draw.
        :return: The root of a tree whose scopes and parameters are drawn without any
            rows.
        """
        root = self.mixture_region(
            number_of_units=1, depth=self.depth, input_models=input_models
        )
        root.draw_scopes(random_number_generator=random_number_generator)
        root.draw_parameters(random_number_generator=random_number_generator)
        return root

    def mixture_region(
        self, *, number_of_units: int, depth: int, input_models: InputModels
    ) -> MixtureRegion:
        """
        :param number_of_units: The number of sum units of the region.
        :param depth: The number of partitions between the region and an input region.
        :param input_models: The models of the input distributions.
        :return: The region with all partitions and regions below, without variables.
        """

        def child_region() -> TreeRegion:
            """
            :return: A region below a partition of the region.
            """
            if depth > 1:
                return self.mixture_region(
                    number_of_units=self.sum_units,
                    depth=depth - 1,
                    input_models=input_models,
                )
            return InputRegion(
                number_of_units=self.input_units,
                is_in_scope=np.zeros(len(self.variables), dtype=bool),
                input_models=input_models,
            )

        return MixtureRegion(
            number_of_units=number_of_units,
            is_in_scope=np.zeros(len(self.variables), dtype=bool),
            partitions=[
                TreePartition(
                    regions=[child_region() for _ in range(self.regions_per_partition)],
                    concentration=self.scope_concentration,
                )
                for _ in range(self.partitions_per_region)
            ],
            concentration=self.weight_concentration,
        )

    @staticmethod
    def sweep(
        *,
        root: MixtureRegion,
        chunks: list[csr_array],
        random_number_generator: np.random.Generator,
    ) -> None:
        """
        Draw the latent variables of every row, then the scopes with all parameters
        integrated out, then the parameters.

        :param root: The state of the sampler, changed in place.
        :param chunks: The features of all rows, in chunks.
        :param random_number_generator: The source of the draws.
        """
        root.clear_statistics()
        for features in chunks:
            number_of_rows = features.shape[0]
            root.evaluate(features=features)
            root.count_rows(
                assignment=UnitAssignment(
                    rows=np.arange(number_of_rows),
                    units=np.zeros(number_of_rows, dtype=np.int64),
                ),
                features=features,
                random_number_generator=random_number_generator,
            )
        root.draw_scopes(random_number_generator=random_number_generator)
        root.draw_parameters(random_number_generator=random_number_generator)
