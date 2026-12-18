Plan (user, 2026-12-17: all in PR #91; benchmark stopped; profile layers and optimize)
- Every change keeps folded == unfolded on numpy, jax, torch; measure before/after on neem-4 (steady.py, likelihood_only.py, gpu_by_line.py)

Done
- Block edges; discrete leaves, sums, first product layer, cross products, read products (3a7f99ffd4 .. f2e45493eb); jax compiles once (8c0b11646b); discrete leaves into products as one matrix product (c59e226836, 2b8dcbe9aa)
- f62862d96b merges main (#1249 landed); 1756760f2b replays the torch likelihood from a CUDA graph (RecordedLogLikelihood, RecordedComputation shared with training). torch GPU likelihood nltcs 1.12 -> 2.28 M, plants 1.15 -> 1.71 M rows/s; at or above cirkit on all 7 measured
- Fewer ops per sum layer: measured, not done; under replay msnbc is GPU bound (bmm + cross products half of 3.3 ms), the rest keeps -inf rows and EM gradients
- Tests at 1756760f2b: 1720 + 9 ORM local, 96 circuit_learning in the container; checks clean; PR description updated
- Final measurement at 1756760f2b (jax, torch, cirkit; GPU and CPU; time and memory, short runs, each alone) in the PR description
- 9547370529: GPU test helper passes random_numbers=None (user agreed); 48 GPU tests pass on neem-4; checks clean
- Hepmass CPU regression: the cross product path's backward on CPU; user keeps the path

Next
- User 2026-12-18: the API breaks are fine
- Nothing else open on this item
