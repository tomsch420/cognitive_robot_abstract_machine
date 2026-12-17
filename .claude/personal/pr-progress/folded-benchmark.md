Plan (user, 2026-12-17: all in PR #91; benchmark stopped; profile layers and optimize)
- Every change keeps folded == unfolded on numpy, jax, torch; measure before/after with profile_layers.py and ours_torch.py

Done
- 3a7f99ffd4 block edges; d2c52c6355 merges #92 (cram2#1249)
- Discrete leaves look values up once per variable (7c8dbc3c77, 7023227a6f); sums without a second log-sum-exp, no index guards (a43e025c7e); no copy of a single child (8575c3bcd3)
- torch GPU likelihood: ad 11.7k -> 49k rows/s, msnbc 657k -> 1.44M; jax ad 20k -> 116k. Torch f32 GPU and CPU table vs cirkit in the PR
- Tests at 8575c3bcd3: 1599 + 9 ORM local, 93 circuit_learning in the container; checks clean

Next
- Further candidates: first product layer of wide circuits (ad, scattered gather), CPU likelihood (1.5-4.5x slower than cirkit)
- User: remove ProbabilityTable.log_probabilities_of_states (only tests call it)?
- User: discuss the ProbabilityTable/nan changes with code owners before review; resume the benchmark runner if its database should be complete
