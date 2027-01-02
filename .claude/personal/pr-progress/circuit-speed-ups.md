**Plan** (cram2#1320, general speed-ups of circuits, split off cram2#1308)
- Get it reviewed and merged into cram2 main.

**Done**
- cram2#1320 at 80af239e83: both reviews worked in, all threads resolved, LucaKro approved; suites and rule check passed on neem-4, CI not read.
- cram2#1308 and #109 at cbbdcff66c (local branch rsq-merge-main): has main up to cram2#1319 and this part, review of 2027-01-01, self review for duplicated code, ImpliedDomain renamed to ImpliedFieldDomain; suites and rule check passed on neem-4, CI not read. Parts 4 to 6 are cut from there.
- The user is fine with the API breaks.

**Next**
- User: cram2#1320 still needs a review that counts for GitHub before it can be merged.
- User: on cram2#1308, the thread on ChoiceWeights is answered (result processing, not a sum unit) and left open.
- Shared-variable bug fix of the cloud session (pr109-shared-variable.patch) is not on the big branch; needs the patch file, then review and tests. The cloud session cannot be read from the laptop session.
- Next split only when the user says so: part 4, rejection-sampling.
