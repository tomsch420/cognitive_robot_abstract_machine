**Plan** (cram2#1324, draft)
- Fix the sign of `10 - matrix` in krrood.symbolic_math; bug found while removing duplicates on cram2#1308.

**Done**
- `Matrix.__rsub__` fixed with a test that fails on main; symbolic math tests pass on neem-4, CI green at bd5ff2f555.

**Next**
- User: review.
