## anemone (plan circuit-learning-methods), tomsch420#80 (draft)

Plan:
- Anemone on tensorized EM: StepSizeScaling.BY_RELATIVE_FLOW (blend α·S + (1−α)·rows·partition-function statistics, full step), StatisticsMomentum (bias-corrected EMA per row), benchmark method RAT-SPN Anemone.

Done:
- Implemented and pushed (commit "Learn circuit parameters by Anemone…"): tensorized/torch/jax EM, methods.py, tests. Local: 154 + 9 ORM passed, new tests fail under mutation.
- PR description: design, deviations (leaves learned; α of Eq. 10; fixed α=0.4), ORM schema break and migration.
- Kickoff code review (/code-review medium --fix 80) running.

Next:
- Apply and push review fixes.
- CI: the fork reports no checks; experiments test_methods not run locally (coraplex ORM generation fails on main: PlanExecutor under TYPE_CHECKING).
- Benchmark run against RAT-SPN and JPT (standing rule).
- Labels new-feature + api-break: missing on fork, named to the user.
