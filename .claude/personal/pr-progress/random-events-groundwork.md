## random-events-groundwork (plan structural-trial-campaigns), tomsch420#83 (draft), upstream cram2#1204 (draft)

Plan:
- Cut Set lookups, type[X] variables, ValueType python type, Bounds normalize, concrete_subclasses dedup from #76's final tree onto main.

Done:
- Cut at 7ef4927934 (identical to #76); review fixes at 020b135666: Set.cpp_set_elements replaces positions_of_elements, from_iterable with None, is_variable_type only type[class]. 143 passed locally; each new test fails without its change. pre-commit clean.
- Fork draft #83 and upstream draft cram2#1204 (new-feature) opened, descriptions list the departures from #76.

Next:
- Developer: port the review fixes into #76 (or accept the stack tip differing)?
- Developer: keep Bounds.normalize/denormalize (used only by tests)? Abstract X in a type[X] domain?
- relation-and-entity-features stacks on this branch.
