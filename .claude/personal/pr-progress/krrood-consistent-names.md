**Plan** (cram2#1322, krrood-wide names, split off cram2#1308)
- Get it reviewed and merged, then cut parts 4 to 6 of cram2#1308 one at a time.

**Done**
- cram2#1322 opened as a draft at 12c2ee7dbb: renames, then HasVariables; suites and rule check passed on neem-4, CI not read.
- cram2#1308 and #109 at ef183b7e73 (local branch rsq-merge-main): the review of 2027-01-02, this part, and the shared-variable fix of the cloud session (88bb9623b7); suites affected by the fix passed on neem-4, CI not read.
- The user is fine with the API breaks.

**Next**
- User: review cram2#1322; tell the code owners about the API breaks before review is requested.
- User: two threads on cram2#1308 are answered and left open (RandomPreference, ConditionOutcomes).
- Next split only when the user says so: part 4, rejection-sampling, on main.
