## random-events-groundwork (plan structural-trial-campaigns), tomsch420#83 (draft), upstream cram2#1204 (draft)

Plan (developer, 2026-12-14: fix the bindings' bugs and design problems in this PR, test on neem-4 with many workers):
- Bugs: float bounds, hash-collided set elements, SimpleEvent.variable_map setter, to_string ownership, pointer-based event hashes, Python simple-set difference_with.
- Design: set elements carry the number of all elements (no hashes), type-checked casts, value hashes on the C++ classes, BorderType in the constructor, std::string by value, no dead contains(ElementaryVariant), wrappers wrap C++ results instead of rebuilding them, comments say what the code does.
- Tests first (Python and C++ gtest); full krrood + probabilistic-models suites on neem-4 (tom-structural-trial-campaigns, 64 workers) against a main baseline.

Done:
- Cut at 7ef4927934 (identical to #76); review fixes at 020b135666. Fork #83 and cram2#1204 drafts open.

Next:
- Implement the bindings plan; neem-4 runs; update both PR descriptions (now beyond a cut of #76).
- Developer: port the fixes into #76? Keep Bounds.normalize/denormalize? Abstract X in type[X]?
