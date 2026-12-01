PR #1109 (draft): port jpt's Cython Impurity into krrood-probabilistic-models, drop pyjpt.

Plan
- Port impurity.pyx as a Cython extension, remove the jpt extra and construction guard, build wheels with cibuildwheel.

Done
- Ported and trimmed impurity.pyx; setup.py, build requires, publish workflow (build-compiled matrix).
- Removed jpt extra, construction.py, exceptions.py; callers use JointProbabilityTree directly.
- Verified 60 random trees identical to pyjpt; krrood_probabilistic_models_test 1946 passed; trials tests pass.
- Optimized impurity (d7add49a17): 1.14-1.96x faster than pyjpt on all 14 circuit learning datasets on neem-4, same leaves; table in PR body.
- Deep trees (min 0.001 and 2 rows) identical to pyjpt; merged cram2/main (83758ff565); sdist ships impurity.pyx (MANIFEST.in); 64 bit counts (MSVC C4244 gone); portable version check.

Next
- JPT authors to agree to LGPL-3.0 relicensing (jpt-dev has no license).
- Windows: wheel builds and imports in install-alone; JPT tests never run on Windows (fork Actions inactive since 2026-10-08). Decide whether to add a Windows test job.
