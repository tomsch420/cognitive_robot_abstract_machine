PR cram2#1130 (draft): tractable regularization (Liu and Van den Broeck 2021), plan item circuit-learning-methods / tractable-regularization.

Plan
- Address Narenvasant's review: NegativeEntropyStrengthError in RegularizedNegativeLogLikelihood; data softening must not copy host arrays inside a recorded CUDA graph step.

Done
- Library, benchmark method, open/closed and naming review fixes (up to d003c55272). Benchmark on 10eb54372b finished 2026-12-03 (circuit-learning-results/tractable-regularization).
- 2026-12-03: confirmed on neem-4 that DiscreteLayerSoftening.possible_states broke CUDA graph recording; fixed with the device copy of node_variables, regression test in test_recorded_training_steps.py; negative entropy strength check for the loss.

Next
- Push the review fixes, reply to the review threads.
- Results table of the finished benchmark into the PR description.
