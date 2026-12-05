Plan
- (none left in this PR)

Done
- RandomRegionGraphLearning (RAT-SPN by tensorized EM, Gaussians truncated to the training range)
- IntegerLayer leaves + data-scaled init in RegionGraph; encoded_rows shared with experiments
- LearningMethod.fit keyword-only everywhere (user decision 2026-12-05, api-break)
- grounded size measured: no blow-up, latent grouping not needed
- code review (medium) fixes: empty rows, missing values, InitialGaussians, seed default
- suites green: krrood_probabilistic_models 2449, krrood 4138, touched experiments/sdt tests 131; affected dirs 314 after review fixes

Next
- developer review; suggest labels new-feature + api-break
