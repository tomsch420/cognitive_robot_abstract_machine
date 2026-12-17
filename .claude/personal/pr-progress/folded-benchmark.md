Plan (user, 2026-12-17: all in PR #91; benchmark stopped; profile layers and optimize)
- Every change keeps folded == unfolded on numpy, jax, torch; measure before/after with profile_layers.py and ours_torch.py

Done
- 3a7f99ffd4 block edges; d2c52c6355 merges #92 (cram2#1249)
- Discrete leaves look values up once per variable (7c8dbc3c77, 7023227a6f); sums without a second log-sum-exp, no index guards (a43e025c7e); no copy of a single child (8575c3bcd3)
- torch GPU likelihood: ad 11.7k -> 49k rows/s, msnbc 657k -> 1.44M; jax ad 20k -> 116k. Torch f32 GPU and CPU table vs cirkit in the PR
- First product layer: torch scatters children into their only parent, jax only under gradients (b2e2ea19cf, c6a566b73d). GPU training on ad: torch 15.5, jax 11.6 ms/batch vs cirkit 25.3
- Tests at c6a566b73d: 1609 + 9 ORM local, 93 circuit_learning in the container; checks clean

Next
- Further candidates: ad likelihood (torch 1.6x, jax 1.3x slower than cirkit), CPU likelihood
- User: remove ProbabilityTable.log_probabilities_of_states (only tests call it)?
- User: discuss the ProbabilityTable/nan/reverse mode changes with code owners before review
