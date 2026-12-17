Plan (user, 2026-12-17: all in PR #91; benchmark stopped; profile layers and optimize)
- Every change keeps folded == unfolded on numpy, jax, torch; measure before/after with profile_layers.py and ours_torch.py

Done
- 3a7f99ffd4 block edges; d2c52c6355 merges #92 (cram2#1249)
- Discrete leaves look values up once per variable (7c8dbc3c77, 7023227a6f); sums without a second log-sum-exp, no index guards (a43e025c7e); no copy of a single child (8575c3bcd3)
- torch GPU likelihood: ad 11.7k -> 49k rows/s, msnbc 657k -> 1.44M; jax ad 20k -> 116k. Torch f32 GPU and CPU table vs cirkit in the PR
- First product layer: torch scatters children into their only parent, jax only under gradients (b2e2ea19cf, c6a566b73d). GPU training on ad: torch 15.5, jax 11.6 ms/batch vs cirkit 25.3
- Tests at c6a566b73d: 1609 + 9 ORM local, 93 circuit_learning in the container; checks clean

- e894cbd846 removes ProbabilityTable.log_probabilities_of_states (user agreed); 1609 tests and checks clean

- 9b8dae1d2c: sums multiply factors of cross products, leaves read slices, unknown mask per variable. torch GPU likelihood ad 145k (cirkit 142k), hepmass 1.89M (1.62M), msnbc 2.20M (2.60M), plants 1.18M (1.33M)
- Tests at 9b8dae1d2c: 1641 + 9 ORM local, 93 circuit_learning in the container; checks clean

Next
- Profiled diamonds (8.9 ms, cirkit 4.6) and power (3.4 ms, cirkit 2.6), 10000 rows: their sums miss the cross product path, as CrossProductRanges needs the factors of a group next to each other in one layer. Proposed, not started: ranges that start anywhere, gathered first; on diamonds also a product layer that mixes cross products with other products (2000 + 200 nodes)
- Open: hepmass CPU training 30% slower since 9b8dae1d2c
- User: discuss the ProbabilityTable/nan/reverse mode/QueryCache changes with code owners before review
