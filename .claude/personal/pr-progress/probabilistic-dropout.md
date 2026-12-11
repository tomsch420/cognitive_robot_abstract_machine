## probabilistic-dropout (plan circuit-learning-methods), tomsch420#79 (draft), upstream cram2#1188 (draft)

Plan:
- ProbabilisticDropout / DroppedNodes / DropoutQueryCache; GradientDescent.dropout on jax and torch; benchmark method RAT-SPN with dropout (keep 0.75/0.75).

Done:
- Implemented and tested (12+ dropout tests; krrood probabilistic models suite and circuit learning tests green on neem-4, 4b4060aa68).
- Code review (medium) handled: observed columns for CrossEntropy, torch generator per training, keep probability validation, test type hints.
- Small benchmark (NLTCS, Plants, jax GPU float32, one seed) in both PR descriptions: test LL equal or marginally better, train-test gap much smaller, about a quarter of the epochs. Results /root/circuit-learning-results/probabilistic-dropout-small, summary /root/probabilistic-dropout-summary.py <results.sqlite> (neem-4 ROS container, worktree /root/probabilistic-dropout).
- Draft upstream PR cram2#1188 opened, labels new-feature + api-break (Loss.evaluate keyword, TorchGradientDescent.step, ORM TrainingState.random_key).

- Narenvasant's review on cram2#1188: losses keyword-only (28c166cbe2), both threads answered and resolved; the draws thread was answered by tomsch420.

Next:
- Narenvasant's re-review (changes requested).
- api-break: discuss with code owners of krrood-probabilistic-models / experiments.
- Fork labels missing (new-feature, api-break) on #79: set by hand.
