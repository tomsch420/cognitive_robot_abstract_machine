Plan
- Benchmark of MSPN and LearnSPN at b84bfeeed1 in tom-mixed-sum-product-network, results table in fork PR #93 and cram2#1266
- User decides: impossible rows beyond the training range (tail component or accept as for JPT)
- User: discuss the API break (learners built from strategies, ORM schema) with the code owners before review is requested

Done
- a21af8f4dc..b84bfeeed1: linear densities, RDC, piecewise linear leaves, MSPN, benchmark method, review fixes
- cram2#1266 opened as draft from the fork branch
- 3369534079: learners take PairwiseDependenceTest, RowClustering, ContinuousLeafFitting; TrainingRows, RowSample; circuits identical bit for bit
- 2cc5803d46: ContingencyCounts shared by GTest, PearsonChiSquareTest and the causal ExampleToPartCheck; inner function in LinearDensityDistribution.moment removed
- Tests in /root/cram-refactor at 2cc5803d46: 776 + 257 passed (3369534079: 2173 + 611 + 97); krrood check exit 0; circuits identical bit for bit
- 0e2c89cbaf: cram2 main (2dbb317a63) merged, references.bib conflict kept both; 2794 + 207 + 33 passed, krrood check exit 0

Next
- When the benchmark ends: add the results table; then sync /opt/cram to 0e2c89cbaf and regenerate its ORM interfaces
