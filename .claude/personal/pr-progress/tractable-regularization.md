## Plan
- Softening + entropy regularization on the circuit's backend, EM hooks, GD loss, regularized HCLT benchmark method (all built)
- Benchmark on neem-4, results into the PR description

## Done
- Draft cram2#1130 opened from the fork branch against cram2 main (label new-feature)
- 19d66031d9 library (510 tests green), 10eb54372b benchmark method (47 green); krrood check clean
- Benchmark running in tom-probabilistic-experiments-ros: /root/circuit-learning-results/tractable-regularization (REGULARIZED_HCLT + HCLT, 14 datasets, first settings)
- f88cae5167 review fixes (softening per variable, unreached mixtures, validation); 42 + 47 tests green
- Decided by the developer: Loss.evaluate override stays positional (called_positionally)

## Next
- Torch speed of the solver in the mini-batch phase (open in PR)
- Add the benchmark table to the PR when the run finishes; check the β/τ grids against the paper's appendix
