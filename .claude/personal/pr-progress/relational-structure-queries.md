**Plan** (PR #109)
- Fix all five open review findings, then profile and speed up; tests run on neem-4 only.

**Done**
- The cut and its port; two code reviews, all findings fixed or refused with an accurate error, pushed at 6ddbdc0437.
- Rejection sampling: every instance is checked against the query and redrawn (fffe186eb5, not code reviewed). Causal queries over open structures stay refused (decided by the user).
- Everything a query states weighs its structures; unstated optional parts keep their default.
- Speed: 5 to 10 times faster for nested and unordered relations, numbers in the PR description.
- Suites and krrood check on neem-4; only the 7 known container-caused failures.

**Next**
- User: review; the API breaks are accepted, tell the code owners before review is requested.
- User: may StructureGrounding take EQL's meaning for missing parts too (changes about 4 tests of test_structure_distribution.py)? It only saves redraws; drawn instances are already right.
- Optional: reuse grounded nested parts across structures for more speed.

