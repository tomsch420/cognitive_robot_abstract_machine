## anemone (plan circuit-learning-methods), tomsch420#80 (draft)

Plan:
- Anemone on tensorized EM: StepSizeScaling.BY_RELATIVE_FLOW, StatisticsMomentum (Gaussian average re-centred every update), RAT-SPN Anemone benchmark method.

Done:
- Implemented, reviewed (/code-review medium --fix), fixes pushed at 4aa4217383. Local at 4aa4217383: 83 passed, 3 skipped (CUDA) in the tensorized EM tests; earlier 154 + 9 ORM passed at 9d6ce0e1c6.
- PR description: design, deviations, ORM schema break and migration.

Next:
- CI: the fork reports no checks; experiments test_methods not run locally (coraplex ORM generation fails on main: PlanExecutor under TYPE_CHECKING).
- Benchmark run against RAT-SPN and JPT (standing rule).
- Labels new-feature + api-break: missing on the fork, named to the user.
