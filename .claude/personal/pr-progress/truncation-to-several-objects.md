**Plan** (cram2#1317, split from cram2#1308)
- Get it reviewed and merged into cram2 main.

**Done**
- Cut onto main after cram2#1311 was merged; methods renamed to the naming rules, same renames on the big branch. Suites and rule check green on neem-4 at 8b22e8e97e. Description holds speed, bug fix, API break and tests.

**Next**
- User: tell the code owners about the API break, then mark ready.
- Next split only when the user says so. Proposed: general circuit speed-ups (9714c216ba, after this one) or part 3, relational-grounding-cleanup (needs nothing).
- The big branch is the local branch rsq-merge-main; push it to origin relational-structure-queries.
