PR #1109 (draft): port jpt's Cython Impurity into krrood-probabilistic-models, drop pyjpt.

Plan
- Port impurity.pyx as a Cython extension, remove the jpt extra and construction guard, build wheels with cibuildwheel.

Done
- Ported and trimmed impurity.pyx; setup.py, build requires, publish workflow (build-compiled matrix).
- Removed jpt extra, construction.py, exceptions.py; callers use JointProbabilityTree directly.
- Verified 60 random trees identical to pyjpt; krrood_probabilistic_models_test 1946 passed; trials tests pass.

Next
- JPT authors to agree to LGPL-3.0 relicensing (jpt-dev has no license).
- Watch the install-alone Windows build of krrood-probabilistic-models in CI.
