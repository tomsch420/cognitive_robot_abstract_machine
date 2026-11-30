## Plan
- Results by 14:00 (user deadline): run learnspn-fast on neem-4 (LearnSPN, JPT, RAT-SPN EM; 14 datasets; 28 CPU / 4 GPU shares; 1500 s training)
- Summarize with /root/circuit-learning-results/summarize_learnspn.py learnspn-fast/results.sqlite into the PR

## Done
- LearnSPN: hard incremental EM (row-alone new cluster, penalty per free parameter), G-test, sampled clustering (most_rows_clustered)
- Review fixes: level renumbering, leaf hash keys, docstrings
- Benchmark grid reduced to {0.2,0.4}x{0.0015}, sequential (circuits do not pickle)

## Next
- Post results table in PR description at ~13:40
- Skipped review nits: restarts<1 validation, duplicated level offsets with BinnedMutualInformation
