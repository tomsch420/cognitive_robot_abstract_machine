**Plan** (split of cram2#1308 after its part cram2#1320)
- Work in the reviews of cram2#1308, then cut its parts 4 to 6 one at a time.

**Done**
- cram2#1320 is merged (2027-01-02).
- cram2#1308 and #109 at 631c249cc8 (local branch rsq-merge-main): has main with cram2#1320 and the review of 2027-01-02 (subpackage relational/structures, HasVariables, sample(number_of_samples=), ConditionTranslator); suites and rule check passed on neem-4, CI not read.
- The user is fine with the API breaks.

**Next**
- User: two threads on cram2#1308 are answered and left open (RandomPreference, ConditionOutcomes).
- User: whether the krrood-wide renames of that review become a part of their own.
- Shared-variable bug fix of the cloud session (pr109-shared-variable.patch) is not on the big branch; needs the patch file, then review and tests.
- Next split only when the user says so: part 4, rejection-sampling.
