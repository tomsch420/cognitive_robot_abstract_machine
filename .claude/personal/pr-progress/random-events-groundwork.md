## random-events-groundwork (plan structural-trial-campaigns), tomsch420#83 (draft), upstream cram2#1204 (draft, api-break, bug-fix)

Plan (developer, 2026-12-14): bindings repair + JPT/free-space fixes; drop Bounds.normalize/denormalize; symbolic values as positions (full fix); update #76 with all of it.

Done:
- Branch at 21c9c3c9ba pushed: Bounds removal, positions fix, foreign-domain events read by element (make_value, SymbolicDistribution.uniform_over_values).
- neem-4 at 21c9c3c9ba: krrood, probabilistic models, experiments only main's failures; speed: nothing slower.
- #76 (structured-randomness) at da1c01ce02: main e0e98e011f + this branch merged, keyword-only calls fixed; all four suites only main's failures. Descriptions of #83, #1204, #76 updated.

Next:
- Code review of the commits after the cut (bindings, JPT, free space, positions).
- Developer: api-break discussion with krrood/semDT code owners; abstract X in type[X] domain.
