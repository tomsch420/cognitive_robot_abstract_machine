## Plan
- Fold the learnspn-memory reruns (msnbc, miniboone, gas) into the PR results when they end
- Memory cap per share starves LearnSPN on large datasets: decide fewer shares or a lower most_rows_clustered

## Done
- LearnSPN + benchmark method; review renames (LearnSumProductNetwork, logarithmic_*, SubcircuitToLearn) and EQL grid (8495e8767a, 16 + 3 tests pass on neem-4)
- Upstream draft cram2#1100 (new-feature); 4 review threads answered and resolved
- Results tables in #59 and #1100: LearnSPN best on nltcs, plants, diamonds, allstate, nyc_green_taxi

## Next
- Skipped review nits: restarts<1 validation, duplicated level offsets with BinnedMutualInformation
