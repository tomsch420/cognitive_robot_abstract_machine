**Plan** (cram2#1309, part 1 of the split of cram2#1308)
- Treat a condition on a missing part as undecided in `and_`, `or_`, `not_`, whatever the order of the operands.
- Let simulated time pass no faster than real time while a ThreadedNode works. Tests run on neem-4 only.

**Done**
- Both fixes with regression tests and documentation, pushed at 1650b88f1f; descriptions and plan updated. CI was green at 25d35b89ca.
- Suites on neem-4 in tree /root/rsq-part; only container-caused failures and one rare UUID flake of SQLite.

**Next**
- User: check CI at 1650b88f1f, discuss the choice of semantics and the API breaks with the code owners, then review.
- Part 2, faster-discrete-distributions, only when the user says so.
