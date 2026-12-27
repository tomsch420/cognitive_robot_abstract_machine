**Plan** (cram2#1309, part 1 of the split of cram2#1308)
- Leave a condition whose left operand is on a missing part undecided in `and_` and `or_`; tests run on neem-4 only.

**Done**
- Fix with regression tests, cut from relational-structure-queries at b2e4ba9936; draft opened, plan and issue 65 updated.
- Suites on neem-4 in tree /root/rsq-part (env /root/rsq-part-env.sh) of both containers; only container-caused failures.

**Next**
- User: tell the code owners about the API break, then review.
- Part 2, faster-discrete-distributions, only when the user says so.
