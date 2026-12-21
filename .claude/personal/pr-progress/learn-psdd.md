cram2#1280 (fork #95), branch learn-psdd.

Plan:
- Address the 6 review threads on cram2#1280: candidate key class; classes for repeated primitives (counts of children, copies keyed by PlannedCopy, factor pairs, search history); rename Vtree -> VariableTree (no abbreviation); prime/sub -> left_factor/right_factor; build the variable tree on BipartiteRegionGraph (user chose).
- Run the LearnPSDD + Strudel + region-graph tests, krrood check, pre-commit; push; reply to and resolve each thread; update the PR description (API section, names).

Done:
- Merged cram2 main into learn-psdd (5418f9c778).

Next:
- Implement the refactors.
