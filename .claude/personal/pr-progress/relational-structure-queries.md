**Plan** (PR #109)
- Fix all five open review findings, then profile and speed up; tests run on neem-4 only.

**Done**
- The cut and its port, reviewed; all 14 findings fixed with regression tests, pushed at 68179828e4.
- Everything a query states weighs its structures; unstated optional parts keep their default.
- Speed: 5 to 10 times faster for nested and unordered relations, numbers in the PR description.
- Suites and krrood check on neem-4; only the 7 known container-caused failures.

**Next**
- User: review; the API breaks are accepted, tell the code owners before review is requested.
- Optional: code review of the rewrite; reuse grounded nested parts across structures for more speed.

