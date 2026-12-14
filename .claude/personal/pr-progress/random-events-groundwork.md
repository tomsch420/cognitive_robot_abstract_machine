## random-events-groundwork (plan structural-trial-campaigns), tomsch420#83 (draft), upstream cram2#1204 (draft, api-break)

Plan (developer, 2026-12-14): bindings repair + JPT/free-space fixes; drop Bounds.normalize/denormalize; symbolic values as positions (full fix); update #76 with all of it.

Done:
- Bounds removal (b4307f91dc), positions fix (924a34f5f8), follow-up (b7e7bc8e83: make_value reads foreign sets by element, tests/experiments pass positions).
- neem-4 at b7e7: probabilistic models 2569 passed; experiments as main.
- #76 merge prepared in worktree scratchpad/wt76 (branch structured-randomness-merge): main e0e98e011f + branch merged, keyword-only call fixes.

Next:
- neem-4: branch krrood suite, #76 suites rerun; speed bench main vs branch (new symbolic workloads).
- Push branch, push #76 merge to origin structured-randomness; update both PR descriptions (upstream-new.md draft) and #76's.
- Developer: api-break discussion with code owners; abstract X in type[X] domain.
