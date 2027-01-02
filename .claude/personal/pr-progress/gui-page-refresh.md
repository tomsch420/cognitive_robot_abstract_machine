**Plan** (cram2#1325, draft)
- Fix refreshing the pages of the model GUI; bug found while removing duplicates on cram2#1308.

**Done**
- The pages delete their rows, not the container of the rows; new tests fail on main, GUI tests pass on neem-4, CI green.

**Next**
- User: review. Conflicts with cram2#1326: whichever merges second keeps the fix in `EvidencePage.clear_evidence_rows`.
