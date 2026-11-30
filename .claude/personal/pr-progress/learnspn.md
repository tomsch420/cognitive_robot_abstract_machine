## Plan
- Benchmark LearnSPN vs RAT-SPN EM and JPT on all 14 datasets (neem-4, /root/circuit-learning-results/learnspn); report the standing rule's metrics in the PR
- Code review pass, push fixes

## Done
- LearnSPN with paper's hard incremental EM clustering, G-test, validation grid; tests pass locally and on neem-4 (185)
- New-cluster scoring = row alone (plants test LL -12.77 vs paper -12.98); clustering ~8x faster via cached logs
- PR description lists deviations

## Next
- When the run finishes: summarize results.sqlite into the PR description
