## anemone (plan circuit-learning-methods), tomsch420#80 (draft), upstream cram2#1193 (draft)

Plan:
- Anemone on tensorized EM: StepSizeScaling.BY_RELATIVE_FLOW, StatisticsMomentum (Gaussian average re-centred every update), RAT-SPN Anemone benchmark method.

Done:
- Implemented and reviewed; head e44f68aa0f (cram2 main merged in; bib conflict resolved, both sides kept). Local at e44f68aa0f: 83 passed, 3 skipped (CUDA) in the tensorized EM tests.
- Small comparison (30 epochs, 1 seed): Anemone best on NLTCS (test −6.058), worst on Diamonds (−18.87 vs mini-batch EM −15.20, plateau).
- Upstream draft cram2#1193 opened from tomsch420:anemone, labels new-feature + api-break.

Next:
- Diamonds plateau: ablation with relative-flow steps for sums/tables, uniform steps for Gaussians.
- CI on cram2#1193; experiments test_methods not run locally (coraplex ORM generation fails on main).
- Benchmark run against RAT-SPN and JPT (standing rule).
- Discuss the api-break (ORM schema) with the code owners.
