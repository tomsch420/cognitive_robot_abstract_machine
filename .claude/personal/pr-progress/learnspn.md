## Plan
- Results by 14:00: learnspn-fast on neem-4 (LearnSPN, JPT, RAT-SPN EM; 14 datasets; 32 shares, 1500 s training)
- Rerun of the 5 LearnSPN runs that hit the per-share memory cap: learnspn-memory (5 shares)
- Summarize both results.sqlite into fork PR #59 and upstream cram2#1100

## Done
- LearnSPN: hard incremental EM, G-test, sampled clustering; review fixes
- Upstream draft PR cram2#1100 (label new-feature)
- learnspn-fast: 34/42 trainings ended; many RAT-SPN and 5 LearnSPN runs out of memory under the share cap

## Next
- Post results tables in both PR descriptions before 14:00
- Skipped review nits: restarts<1 validation, duplicated level offsets with BinnedMutualInformation
