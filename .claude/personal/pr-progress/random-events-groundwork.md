## random-events-groundwork (plan structural-trial-campaigns), tomsch420#83 (draft), upstream cram2#1204 (draft, api-break)

Plan (developer, 2026-12-14: fix the bindings' bugs and design problems in this PR, test on neem-4 with many workers, no speed loss):
- Bindings repair, plus the JPT and free-space fixes exact bounds exposed; then review.

Done:
- Commits through 787346a4c8 pushed: cut, review fixes, bindings, JPT leaves, free-space connectivity (rounding_error 1e-6, index-based edges).
- neem-4 suites vs main at 787346a4c8: every failure also fails on main (env or flaky). Speed: nothing slower; symbolic sets 10-300x faster, free space 2.06 s vs 2.44 s.
- Both PR descriptions updated; api-break added upstream.

Next:
- Code review of the bindings, JPT and free-space commits (kickoff review covered only the cut).
- Developer: discuss api-break with krrood/semDT code owners; port to #76? Bounds.normalize/denormalize? Abstract X in type[X]? Set.hash_map collisions in probabilistic models.
