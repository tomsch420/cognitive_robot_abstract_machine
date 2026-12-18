Plan
- Benchmark of MSPN and LearnSPN at b84bfeeed1 in tom-mixed-sum-product-network, results table in fork PR #93 and cram2#1266
- User decides: impossible rows beyond the training range (tail component or accept as for JPT)
- User: discuss the API break (learners built from strategies, ORM schema) with the code owners before review is requested

Done
- a21af8f4dc..b84bfeeed1: linear densities, RDC, piecewise linear leaves, MSPN, benchmark method, review fixes
- cram2#1266 opened as draft from the fork branch
- 3369534079: learners take PairwiseDependenceTest, RowClustering, ContinuousLeafFitting; TrainingRows, RowSample; circuits identical bit for bit
- Tests at 3369534079 in /root/cram-refactor (copy beside the benchmark): 2173 + 611 + 97 passed, 13 skipped; krrood check exit 0; ORM regenerated in the copy

Next
- When the benchmark ends: add the results table; then sync /opt/cram to 3369534079 and regenerate its ORM interfaces
