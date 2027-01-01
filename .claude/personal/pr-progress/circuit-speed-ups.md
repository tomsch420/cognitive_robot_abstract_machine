**Plan** (cram2#1320, general speed-ups of circuits, split off cram2#1308)
- Get it reviewed and merged into cram2 main.

**Done**
- Cut from 9714c216ba and df90a0744c; suites, rule check and speed comparison on neem-4 at 3868719294.
- Review of 2027-01-01 (one comment) answered and resolved: every unit adds its own variables (add_variables_to) instead of type checks in ProductUnit.
- `int(value)` in the likelihood of an integer is right: conditioning cuts 1.5 down to 1 as well.
- cram2#1308 and #109 have main (with cram2#1319) and this part merged (local branch rsq-merge-main). Review of cram2#1308 of 2027-01-01 (13 comments) worked in at 4ed6aec4fa, tested on neem-4; 10 threads resolved.
- Self review of cram2#1308 for duplicated code: 39c5a2d0c6 (code) and ff6d3f7249 (tests), same behaviour and speed, tested on neem-4 (CI not read), pushed, descriptions updated. Parts 4 to 6 are cut from there.

**Next**
- condition_on_point_in_place and conditioned_on_point (rx circuit) share a filter in this pull request too; the big branch moves it to GroundableCircuit.modelled_values. Bring it here only if the user wants it.
- User: on cram2#1308, decide whether ImpliedDomain is renamed (it is on main); threads on ChoiceWeights and ConditionOutcomes are answered and left open.
- User: tell the code owners about the API break (condition_on_stated_structure, own subclasses of Unit); the PR is marked ready.
- Shared-variable bug fix of the cloud session (pr109-shared-variable.patch) is not on the big branch; needs the patch file, then review and tests. The cloud session cannot be read from the laptop session.
- Next split only when the user says so: part 4, rejection-sampling.
