"""
Tests of the chunked log-likelihood evaluation of the circuit learning benchmark.
"""

from __future__ import annotations

# %% imports
import os
from dataclasses import dataclass

import jax.numpy as jnp
import numpy as np
import pytest
import torch
from krrood_compute_resources.memory import DeviceMemory
from krrood.random_events.variable import Continuous
from sortedcontainers import SortedSet

from experiments.circuit_learning.evaluation import ChunkedLogLikelihoodEvaluation
from experiments.circuit_learning.exceptions import ChunkTooLargeForMemoryError
from krrood.probabilistic_models.learning.structure.region_graph.region_graph import (
    RegionGraph,
)

# %% mimics


@dataclass(kw_only=True)
class FixedFreeMemory(DeviceMemory):
    """
    Device memory with a fixed number of free bytes.
    """

    free: int
    """
    The bytes reported free.
    """

    def free_bytes(self) -> int:
        return self.free


@pytest.fixture
def host_circuit():
    """
    :return: A random circuit over four continuous variables, with numpy parameters.
    """
    variables = SortedSet([Continuous(name=f"x{index}") for index in range(4)])
    return (
        RegionGraph(variables=variables, depth=1, repetitions=2)
        .create_random_region_graph()
        .to_probabilistic_circuit(input_units=2, sum_units=2)
    )


@pytest.fixture
def jax_circuit(host_circuit):
    """
    :return: The random circuit with jax parameters.
    """
    return host_circuit.to_namespace(namespace=jnp)


# %% jax circuits


def test_chunked_log_likelihoods_of_a_jax_circuit_are_those_of_its_host_circuit():
    """
    A jax circuit evaluated in chunks, the last one shorter, gives every row the log-
    likelihood its numpy circuit gives it.
    """
    variables = SortedSet([Continuous(name=f"x{index}") for index in range(4)])
    host = (
        RegionGraph(variables=variables, depth=1, repetitions=2)
        .create_random_region_graph()
        .to_probabilistic_circuit(input_units=2, sum_units=2)
    )
    rows = np.random.default_rng(0).normal(size=(10, 4))
    evaluation = ChunkedLogLikelihoodEvaluation(
        circuit=host.to_namespace(namespace=jnp), chunk_rows=4
    )
    np.testing.assert_allclose(
        evaluation.compute_log_likelihoods(rows=rows),
        host.log_likelihood(events=rows),
        rtol=1e-5,
    )


# %% chunks fitting in memory


def test_chunks_have_the_rows_whose_measured_memory_fits(jax_circuit):
    """
    The chunks have as many rows as the free memory holds at the bytes per row that a
    chunk of the probe rows needs.
    """
    rows = np.random.default_rng(0).normal(size=(64, 4))
    probe = ChunkedLogLikelihoodEvaluation(circuit=jax_circuit, chunk_rows=8)
    bytes_per_row = probe.chunk_bytes(chunk=rows[:8]) / 8

    evaluation = ChunkedLogLikelihoodEvaluation.fitting_in_memory(
        circuit=jax_circuit,
        memory=FixedFreeMemory(free=int(10.5 * bytes_per_row)),
        rows=rows,
        probe_rows=8,
    )

    assert evaluation.chunk_rows == 10


def test_the_rows_fitting_in_memory_are_not_limited_to_a_chunk(jax_circuit):
    """
    Twice the memory fits twice the rows, however many rows a chunk has by default.
    """
    rows = np.random.default_rng(0).normal(size=(64, 4))
    probe = ChunkedLogLikelihoodEvaluation(circuit=jax_circuit, chunk_rows=8)
    bytes_per_row = probe.chunk_bytes(chunk=rows[:8]) / 8
    wanted_rows = 2 * ChunkedLogLikelihoodEvaluation.chunk_rows

    fitting = ChunkedLogLikelihoodEvaluation.rows_fitting_in_memory(
        circuit=jax_circuit,
        memory=FixedFreeMemory(free=int((wanted_rows + 0.5) * bytes_per_row)),
        rows=rows,
        probe_rows=8,
    )

    assert fitting == wanted_rows


def test_chunks_have_at_most_the_default_rows(jax_circuit):
    """
    However much memory is free, a chunk has at most the default number of rows.
    """
    evaluation = ChunkedLogLikelihoodEvaluation.fitting_in_memory(
        circuit=jax_circuit,
        memory=FixedFreeMemory(free=2**62),
        rows=np.random.default_rng(0).normal(size=(64, 4)),
        probe_rows=8,
    )

    assert evaluation.chunk_rows == ChunkedLogLikelihoodEvaluation.chunk_rows


def test_a_memory_without_room_for_one_row_is_refused(jax_circuit):
    """
    If not even one row fits in the free memory, no evaluation is made.
    """
    with pytest.raises(ChunkTooLargeForMemoryError):
        ChunkedLogLikelihoodEvaluation.fitting_in_memory(
            circuit=jax_circuit,
            memory=FixedFreeMemory(free=1),
            rows=np.random.default_rng(0).normal(size=(64, 4)),
            probe_rows=8,
        )


# %% host circuits


def test_threads_evaluate_the_chunks_of_a_host_circuit_in_order(host_circuit):
    """
    Several threads give every row the log-likelihood the circuit gives it at once.
    """
    rows = np.random.default_rng(0).normal(size=(50, 4))

    log_likelihoods = ChunkedLogLikelihoodEvaluation(
        circuit=host_circuit, chunk_rows=3, threads=4
    ).compute_log_likelihoods(rows=rows)

    np.testing.assert_allclose(
        log_likelihoods, host_circuit.log_likelihood(events=rows), rtol=1e-12
    )


def test_a_host_circuit_uses_every_processor_core_of_the_process(host_circuit):
    """
    With enough memory, every core the process may run on evaluates chunks of the most
    rows of a host chunk.
    """
    evaluation = ChunkedLogLikelihoodEvaluation.fitting_in_memory(
        circuit=host_circuit,
        memory=FixedFreeMemory(free=2**62),
        rows=np.random.default_rng(0).normal(size=(64, 4)),
        host_chunk_rows=16,
    )

    assert evaluation.threads == len(os.sched_getaffinity(0))
    assert evaluation.chunk_rows == 16


def test_the_threads_of_a_host_circuit_share_the_free_memory(host_circuit):
    """
    The chunks of all threads together hold at most the rows that fit in the memory.
    """
    rows = np.random.default_rng(0).normal(size=(256, 4))
    probe = ChunkedLogLikelihoodEvaluation(circuit=host_circuit, chunk_rows=256)
    bytes_per_row = probe.chunk_bytes(chunk=rows) / 256

    evaluation = ChunkedLogLikelihoodEvaluation.fitting_in_memory(
        circuit=host_circuit,
        memory=FixedFreeMemory(free=int(2 * bytes_per_row)),
        rows=rows,
        host_probe_rows=256,
    )

    assert 1 <= evaluation.threads * evaluation.chunk_rows <= 3


# %% torch circuits


def test_a_large_probe_that_would_not_fit_is_never_evaluated(host_circuit, monkeypatch):
    """
    The memory of a torch circuit is measured on few rows only if more would not fit.
    """
    probed_rows = []

    def chunk_bytes(evaluation, *, chunk) -> int:
        """
        :return: A hundred bytes per row of the chunk, whose size is recorded.
        """
        probed_rows.append(len(chunk))
        return 100 * len(chunk)

    monkeypatch.setattr(ChunkedLogLikelihoodEvaluation, "chunk_bytes", chunk_bytes)

    fitting = ChunkedLogLikelihoodEvaluation.rows_fitting_in_memory(
        circuit=host_circuit.to_namespace(namespace=torch),
        memory=FixedFreeMemory(free=2000),
        rows=np.zeros((256, 4)),
    )

    assert fitting == 20
    assert max(probed_rows) <= fitting
