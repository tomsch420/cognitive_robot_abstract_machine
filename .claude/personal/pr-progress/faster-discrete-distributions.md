**Plan** (cram2#1311, part 2 of the split of cram2#1308)
- Get part 2 reviewed and merged into cram2 main.

**Done**
- Cut onto main, with the bug fix a42ef1c42a added by decision of the user (2027-01-01). Suites and rule check green on neem-4 at 5e5acbedba; draft open, label bug-fix.
- cram2#1308 / #109 at be503f4bc1 (local branch rsq-merge-main): main merged, patch v4 of cloud session session_01T5nTYRetHsEwgyRzZEj4rA applied (weighing by objects, speed), suites and rule check green. That patch is not code reviewed.

**Next**
- User: tell the code owners about the API break, then mark ready.
- User decides the order after this one. Proposed: truncating to several objects (b52149f225, b5cbb57cec, b820e8faef), then circuit speed-ups (9714c216ba), both on main; then parts 3 to 6.
- Open the next pull request only when the user says so.
