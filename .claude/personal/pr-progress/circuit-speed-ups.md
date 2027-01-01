**Plan** (cram2#1320, general speed-ups of circuits, split off cram2#1308)
- Get it reviewed and merged into cram2 main.

**Done**
- Cut from 9714c216ba and df90a0744c; suites, rule check and speed comparison on neem-4 at 3868719294.
- f726ee532e: the filter of the self review (GroundableCircuit.modelled_values) is here too, as the user asked; suites and rule check on neem-4 passed, CI not read; merged into the big branch.
- Review of 2027-01-01 (one comment) answered and resolved: every unit adds its own variables (add_variables_to) instead of type checks in ProductUnit.
- `int(value)` in the likelihood of an integer is right: conditioning cuts 1.5 down to 1 as well.
- cram2#1308 and #109 have main (with cram2#1319) and this part merged (local branch rsq-merge-main). Review of cram2#1308 of 2027-01-01 (13 comments) worked in at 4ed6aec4fa, tested on neem-4; 10 threads resolved.
- Self review of cram2#1308 for duplicated code: 39c5a2d0c6 (code) and ff6d3f7249 (tests), same behaviour and speed, tested on neem-4 (CI not read), pushed, descriptions updated. Parts 4 to 6 are cut from there.
- cram2#1308: ImpliedDomain renamed to ImpliedFieldDomain at 1e9366626e, all suites and the rule check passed on neem-4, thread resolved. The user is fine with the API breaks.

**Next**
- User: on cram2#1308, the thread on ChoiceWeights is answered (result processing, not a sum unit) and left open.
- User: tell the code owners about the API break (condition_on_stated_structure, own subclasses of Unit); the PR is marked ready.
- Shared-variable bug fix of the cloud session (pr109-shared-variable.patch) is not on the big branch; needs the patch file, then review and tests. The cloud session cannot be read from the laptop session.
- Next split only when the user says so: part 4, rejection-sampling.
