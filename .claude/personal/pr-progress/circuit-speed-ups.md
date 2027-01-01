**Plan** (cram2#1320, general speed-ups of circuits, split off cram2#1308)
- Get it reviewed and merged into cram2 main.

**Done**
- Cut from 9714c216ba and df90a0744c; suites, rule check and speed comparison on neem-4 at 4710982533.
- `int(value)` in the likelihood of an integer is right: conditioning cuts 1.5 down to 1 as well.
- cram2#1308 and #109 have main (with cram2#1319) and this part merged, at 21c2d588a3 (local branch rsq-merge-main); files identical to the tested 2af1d8e5f9.

**Next**
- User: tell the code owners about the API break (condition_on_stated_structure), then mark ready.
- Shared-variable bug fix of the cloud session (pr109-shared-variable.patch) is not on the big branch; needs the patch file, then review and tests. The cloud session cannot be read from the laptop session.
- Next split only when the user says so: part 4, rejection-sampling.
