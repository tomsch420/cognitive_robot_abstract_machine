## probabilistic-dropout (plan circuit-learning-methods), tomsch420#79 (draft)

Plan:
- Tests first, then ProbabilisticDropout / DroppedNodes / DropoutQueryCache in learning/parameters/gradient_descent/probabilistic_dropout.py.
- Loss.evaluate takes dropped_nodes; GradientDescent.dropout; jax key in TrainingState, torch seeded generator (no CUDA graph replay under dropout).
- Benchmark method RAT-SPN, gradient descent with probabilistic dropout (keep 0.75/0.75).

Done:
- Branch, draft PR #79, item recorded in progress. Paper read: section 3.2; keep probabilities; root excluded; per-row masks.

Next:
- Implement and test; run krrood format/check; code review via plan.kickoff_review.
- Labels to set by hand: new-feature (missing on the fork).
