## probabilistic-dropout (plan circuit-learning-methods), tomsch420#79 (draft), upstream cram2#1188 (draft)

Plan:
- ProbabilisticDropout / DroppedNodes / DropoutQueryCache; GradientDescent.dropout on jax and torch; benchmark method RAT-SPN with dropout (keep 0.75/0.75).

Done:
- Implemented and tested (12+ dropout tests; krrood probabilistic models suite and circuit learning tests green on neem-4, 4b4060aa68).
- Code review (medium) handled: observed columns for CrossEntropy, torch generator per training, keep probability validation, test type hints.
- Draft upstream PR cram2#1188 opened, labels new-feature + api-break (Loss.evaluate keyword, TorchGradientDescent.step, ORM TrainingState.random_key).

Next:
- Small benchmark on neem-4 (/root/circuit-learning-results/probabilistic-dropout-small, worktree /root/probabilistic-dropout): add results to both PR descriptions.
- api-break: discuss with code owners of krrood-probabilistic-models / experiments.
- Fork labels missing (new-feature, api-break) on #79: set by hand.
