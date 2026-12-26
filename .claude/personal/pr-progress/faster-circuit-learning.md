**Plan**
- Speed up the slow parts of circuit learning found by profiling, with identical results, and fix the lower tail of truncated normal distributions on torch.

**Done**
- Draft pull request #108 with all speed fixes, the torch fix and their tests.
- Missing symbolic values stay NaN; unknown ones raise a KeyError.
- Merged into survey-full-run (#103).

**Next**
- Review by the user.
