**Plan** (PR #109)
- Fix all five open review findings, then profile and speed up; tests run on neem-4 only.

**Done**
- The cut and its port; two code reviews, all findings fixed or refused with an accurate error, pushed at 6ddbdc0437.
- Rejection sampling: every instance is checked against the query and redrawn (fffe186eb5), and structures follow EQL for missing parts (2e093475a7), and `and_`/`or_` leave a condition on a missing part undecided (b2e4ba9936); none of it is code reviewed. Causal queries over open structures stay refused (decided by the user).
- Draft opened against cram2 main: cram2#1308 (same branch; keep both descriptions in step).
- Everything a query states weighs its structures; unstated optional parts keep their default.
- Speed: 5 to 10 times faster for nested and unordered relations, numbers in the PR description.
- Suites and krrood check on neem-4; only the 7 known container-caused failures.

**Next**
- User: review; the API breaks are accepted, tell the code owners before review is requested.
- Optional: code review of the rejection sampling and of the missing-part meaning.
- Optional: reuse grounded nested parts across structures for more speed.

