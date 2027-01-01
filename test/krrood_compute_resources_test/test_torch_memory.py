"""
Tests of the memory of the CUDA devices torch stores tensors on.
"""

from __future__ import annotations

# %% imports
import torch

from krrood_compute_resources.torch_memory import TorchDeviceMemory

# %% device


def test_the_default_device_is_the_first_one():
    """
    The default names its index, without which torch cannot limit the memory of a
    process.
    """
    assert TorchDeviceMemory().device == torch.device("cuda", 0)
