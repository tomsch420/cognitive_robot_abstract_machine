"""
The memory of the CUDA devices torch stores tensors on.
"""

from __future__ import annotations

# %% imports
from dataclasses import dataclass, field

import torch

from krrood_compute_resources.memory import PeakTrackingMemory

# %% memory of a torch device


@dataclass(kw_only=True)
class TorchDeviceMemory(PeakTrackingMemory):
    """
    The memory of a CUDA device torch stores tensors on.
    """

    device: torch.device = field(default_factory=lambda: torch.device("cuda", 0))
    """
    The CUDA device, the first one by default.
    """

    def free_bytes(self) -> int:
        free, _ = torch.cuda.mem_get_info(self.device)
        return free

    def total_bytes(self) -> int:
        """
        :return: The size of the whole memory of the device.
        """
        _, total = torch.cuda.mem_get_info(self.device)
        return total

    def limit_process(self, *, budget_bytes: int) -> None:
        """
        Make torch refuse to allocate more than a budget in this process.

        :param budget_bytes: The most bytes torch may allocate on the device.
        """
        torch.cuda.set_per_process_memory_fraction(
            min(budget_bytes / self.total_bytes(), 1.0), self.device
        )

    def in_use_bytes(self) -> int:
        return torch.cuda.memory_allocated(self.device)

    def peak_bytes(self) -> int:
        return torch.cuda.max_memory_allocated(self.device)

    def reset_peak(self) -> None:
        torch.cuda.reset_peak_memory_stats(self.device)
