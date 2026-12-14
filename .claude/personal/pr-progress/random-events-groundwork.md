## random-events-groundwork (plan structural-trial-campaigns), tomsch420#83 (draft), upstream cram2#1204 (draft)

Plan:
- Cut Set lookups, type[X] variables, ValueType python type, Bounds normalize, concrete_subclasses dedup from #76's final tree onto main.

Done:
- Cut at 7ef4927934; all 11 files identical to #76. Tests (bounds, ormatic utils, specificity, random_events): 139 passed; 9/10 new tests fail on main's sources. pre-commit clean.
- Fork draft #83 and upstream draft cram2#1204 (new-feature) opened; item recorded in progress.

Next:
- Code review via plan.kickoff_review; push fixes.
- Ask developer: keep Bounds.normalize/denormalize (used only by tests)?
- relation-and-entity-features stacks on this branch.
