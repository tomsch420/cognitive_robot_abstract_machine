PR cram2#1118 (draft): sparse circuits by pruning and growing (Dang et al. 2022), plan item circuit-learning-methods / prune-and-grow.

Plan
- Library: edge flows, eFlow pruning, growing, prune/grow/relearn loop (done).
- Benchmark method PruningAndGrowingFromHiddenChowLiuTree (done).
- Benchmark run on neem-4, results table in the PR.

Done
- Library and benchmark method pushed (370a0159cb, f2c4e2858a); review fixes e5f986ad57 (untracked stray impurity.cpp, NaN stop rule, fraction range, one edge per unit on ties, Growing field).
- Tests on neem-4 tom-krrood-probabilistic (/root/prune-and-grow, env /root/prune-and-grow-env.sh): 17 library, 39 benchmark, 1182 tensorized+learning pass; krrood check clean.
- Benchmark started 2026-12-01 in tom-probabilistic-experiments-ros (restarted: NVML had failed): PRUNING_AND_GROWING + HIDDEN_CHOW_LIU_TREE, 14 datasets, first settings; output /root/circuit-learning-results/prune-and-grow, notes prune-and-grow-NOTES.md.

Next
- When the run finishes: results table (all standing rule metrics) into the PR description.
