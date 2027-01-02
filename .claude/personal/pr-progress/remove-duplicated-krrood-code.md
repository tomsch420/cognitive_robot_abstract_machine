**Plan** (cram2#1326, draft)
- Bring the removal of duplicated code of cram2#1308 to main on its own, mechanical changes in commits of their own.

**Done**
- Cut from 820539b9dc to bc103e3573 of the big branch; tested on neem-4, only the failures main has in that container.
- Three commits: relocated import (basstler relocate-import), mechanical changes (basstler split-mechanical), the rest (3f5426756d).

**Next**
- User: review the last commit; tell the code owners of the API breaks before review is requested.
- Conflicts with cram2#1325: keep its fix in `EvidencePage.clear_evidence_rows`.
