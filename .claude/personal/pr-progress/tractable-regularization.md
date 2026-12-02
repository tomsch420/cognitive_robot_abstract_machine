## Plan
- Port prototype regularization.py into learning/parameters/tractable_regularization/, computed on the circuit's backend (edge matrices), not host numpy
- Hook into TensorizedExpectationMaximization (softened likelihood, regularized edge counts) and a GD Loss
- Benchmark method REGULARIZED_HIDDEN_CHOW_LIU_TREE; run on neem-4
- Tests first; run on neem-4 worktree /root/tractable-regularization

## Done
- Branch tractable-regularization off cram2 main aeffc59c56; fork draft PR #64; plan item recorded in progress

## Next
- neem-4 worktree + env script; tests for softening, entropies, regularized weights
