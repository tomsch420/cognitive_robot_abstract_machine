Plan (user, 2026-12-17: all in PR #91; benchmark stopped; profile layers and optimize)
- Every change keeps folded == unfolded on numpy, jax, torch; measure before/after on neem-4 (steady.py, ours_timing_long.py, prof_ours2.py)

Done
- Block edges (3a7f99ffd4); merges #92 (d2c52c6355); discrete leaves, sums, single child, first product layer, cross products anywhere, read products (7c8dbc3c77 .. f2e45493eb); jax compiles once (8c0b11646b)
- c59e226836 + 2b8dcbe9aa: discrete leaves multiplied into their products as one matrix product (dense tables, one factor per variable). GPU training ad: torch 8.4 -> 3.7, jax 7.9 -> 2.2 ms/batch (cirkit 25.3); jax compile +3 to 5 s from precision="highest"
- Tests at 2b8dcbe9aa: 1695 + 9 ORM local, 93 circuit_learning in the container; checks clean; PR description updated
- Option 2 (root sum 0.77 ms) investigated: host launch overhead of ~29 torch ops per sum layer, GPU work only 0.06 to 0.38 ms; nothing changed

Next
- Open: hepmass CPU training 30% slower since 9b8dae1d2c
- Not approved: fewer ops per sum layer or CUDA graphs for the likelihood; sums without the permuted copy before bmm; CPU contraction by device
- User: discuss the ProbabilityTable/nan/reverse mode/QueryCache changes with code owners before review
