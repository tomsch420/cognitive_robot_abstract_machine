Plan
- IntegerLayer leaves for integer variables in RegionGraph
- data-scaled Gaussian initialization
- RAT-SPN LearningMethod trained by tensorized EM (jax, imported in fit)
- truncate Gaussians to the training range after training
- tests: integer support, draws in bounds, grounding variables match JPT, campaign finds WindUp -> Release
- measure grounded size vs folded JPT

Done
- branch + draft PR #73 on faster-structure-grounding

Next
- tests for IntegerLayer leaves
