**Plan** (cram2#1319, part 3 of the split of cram2#1308)
- Get it reviewed and merged into cram2 main.

**Done**
- Renames only, made with basstler code-modification rename: module relational_grounding, assignment_key, instance_statistics. Suites and rule check green on neem-4 at da4f6aa73e; basstler's triage: 0 of 6 files need review.
- Parts without variables and the error for open relations moved to part 5 (they change behaviour).
- cram2#1308 and #109 have main (with cram2#1317) and this part merged, at de61c69ce8 (local branch rsq-merge-main); files identical to the tested 2af1d8e5f9.

**Next**
- User: tell the code owners about the API break, then mark ready.
- Shared-variable bug fix of the cloud session (pr109-shared-variable.patch) is not on the big branch yet; needs the patch file, then review and tests.
- Next split only when the user says so: circuit speed-ups (9714c216ba) or part 4, rejection-sampling.
