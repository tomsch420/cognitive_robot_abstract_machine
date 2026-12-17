Plan (user, 2026-12-17: all in PR #91; benchmark stopped; profile layers and optimize)
- Discrete leaves: state index once per variable (rows x variables), one gather per node into a table padded once; unknown values read a column of log 1; known mask only when a cache reads it
- Sum layers: one weight normalization instead of two log-sum-exps per call; no concat of a single child; fewer guard kernels
- First product layer of wide circuits (AD: 194 children per node, 6.4 ms)
- Every change keeps folded == unfolded on numpy, jax, torch; measure before/after with profile_layers.py (torch GPU and CPU) and the cirkit table

Done
- 3a7f99ffd4 block edges; d2c52c6355 merges #92 (cram2#1249)
- GPU table vs cirkit in the PR; torch f32 GPU: ours 2.5-10x faster training than cirkit except AD (5x slower)
- Profile (torch GPU): AD likelihood 79% in the discrete leaves (10 passes over rows x 155600 nodes, 100x redundant per node); each sum layer ~1.3 ms host time for 0.12 ms GPU (45 kernel launches)

Next
- Tests for folded discrete layers with unknown and out-of-domain values on all backends, then the discrete leaf change
