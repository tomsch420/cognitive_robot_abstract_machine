**Plan** (PR #109)
- Three-way merge of #76's final tree (ed4f2aa36a) with main a86c4faca5, taken as a cut, main's reviewed code winning.
- Port structure drawing and entity choice onto the modules cram2#1241 split `parameterizer` into.
- Test on neem-4 in the existing containers; then krrood check, code review, PR description.

**Done**
- The cut, its port, copied patterns keeping implied domains, documentation.
- Code review (`medium --fix 109`): 9 of 14 findings fixed with regression tests, pushed at 61cc618bd8.
- krrood, probabilistic models and causal experiments suites, and krrood check, at 61cc618bd8; only container-caused failures.
- PR description with API breaks, migration and the 5 open findings.

**Next**
- Decide the 5 open findings listed in the PR description (stated values not weighing structures first).
- Discuss the API breaks with the code owners before review is requested.

