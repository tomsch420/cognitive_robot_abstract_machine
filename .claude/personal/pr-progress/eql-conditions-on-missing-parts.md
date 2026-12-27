**Plan** (cram2#1309, part 1 of the split of cram2#1308)
- Leave a condition whose left operand is on a missing part undecided in `and_` and `or_`.
- Let simulated time pass no faster than real time while a ThreadedNode works (user asked for it in this pull request). Tests run on neem-4 only.

**Done**
- Both fixes with regression tests, pushed at 25d35b89ca; descriptions and plan updated. The user marked the pull request ready.
- Suites on neem-4 in tree /root/rsq-part of tom-krrood-disabled-rules (coraplex, cramph) and tom-krrood-probabilistic (krrood); only container-caused failures.

**Next**
- User: check CI at 25d35b89ca, tell the code owners about the EQL API break, then review.
- Part 2, faster-discrete-distributions, only when the user says so.
