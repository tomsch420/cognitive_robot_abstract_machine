## Plan
- Fold the learnspn-memory reruns (msnbc, miniboone, gas) into the PR results when asked
- Memory cap per share starves LearnSPN on large datasets: decide fewer shares or a lower most_rows_clustered

## Done
- LearnSPN + benchmark method, review renames, EQL grid, integer leaves
- Shared TopDownStructureLearning + DiscreteLeafFitting used by LearnSPN and JPT (f71c207b05); JPT kw_only, c45 -> expand (api-break on cram2#1100)
- Tests on neem-4: krrood_probabilistic_models_test 2119 passed, krrood_test causal + feature extraction 275 passed, benchmark method tests 5 passed
- Results tables in #59 and #1100

## Next
- api-break: discuss with code owners before review
- Skipped review nits: restarts<1 validation, duplicated level offsets with BinnedMutualInformation
