Plan
- cram2#1292: let a repository disable `krrood check` rules with `disabled-rules` in `[tool.krrood.check]`, and release krrood 26.12.1.

Done
- Version bump and changelog of krrood 26.12.1; merging publishes it to PyPI, now with #1241 too.
- Setting, errors, tests and documentation; skills respect it.
- Review of 2026-12-22 answered at ba9b7c8e0b: 10 of 11 threads resolved, cram2/main merged.

Next
- Tom decides whether to migrate basstler's regular_expression here (open thread on check_configuration.py).
- Await CI and re-review; API breaks to be discussed with the code owners.
- Possible follow-up: print the rule's name with each violation.
