## anemone (plan circuit-learning-methods), tomsch420#80 (draft)

Plan:
- Tests first: TD from the partition-function pass on a hand-built circuit; per-node blend α·F/(α·F+(1−α)·TD) toward the full update on the RAT-SPN case; momentum average with bias correction.
- tensorized_expectation_maximization.py: partition-function query cache, StepSizeScaling, statistics_momentum, rows since update; SufficientStatistics.scaled.
- torch/jax backends: one generic statistics-of-a-log-likelihood gradient, rows, momentum state.
- methods.py: Anemone RAT-SPN benchmark method (α=0.4, β=0.9, batch 512, update every batch).

Done:
- Read the paper's TeX: Eq. 7, App. D.2 Eq. 10 (α form), Sec. 5.1 momentum, App. B.4 TD by autodiff.
- Branch, draft PR #80, plan record.

Next:
- Implement and test; then kickoff review; announce on #41.

Decisions:
- Leaves get the TD-weighted blend (the paper's leaves have no parameters); α is Eq. 10's step size (the paper's α=η/(η−1) is inconsistent with it).
- Labels new-feature is missing on the fork: name it to the user.
