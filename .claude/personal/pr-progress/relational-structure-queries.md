**Plan** (PR #109)
- Fix all five open review findings, then profile and speed up; tests run on neem-4 only.

**Done**
- The cut and its port; two code reviews, all findings fixed or refused with an accurate error, pushed at 6ddbdc0437.
- Everything a query states weighs its structures; unstated optional parts keep their default.
- Speed: 5 to 10 times faster for nested and unordered relations, numbers in the PR description.
- Suites and krrood check on neem-4; only the 7 known container-caused failures.

**Next**
- User: review; the API breaks are accepted, tell the code owners before review is requested.
- Decided by the user: a causal query over an open structure stays refused. Samples are proposals: conditions the model cannot express are enforced by rejection sampling, and every sample is checked to be one the query would select. "If there is such a part" is to be written with `implies`.
- Not started: replace ConditionOnUnmodeledParameterError and the refusal of e.g. `price > calories` by rejection; check instances of drawn structures against the original query's conditions (nested patterns keep their variable); redraw until enough are accepted, with a bound.
- Found: a condition on a part an instance lacks holds negated in StructureConditionTranslator (`type_(courses[1]) != Dessert` draws one-course menus) but not in plain EQL. Aligning it changes about 4 tests of test_structure_distribution.py: confirm with the user.
- Optional: reuse grounded nested parts across structures for more speed.

