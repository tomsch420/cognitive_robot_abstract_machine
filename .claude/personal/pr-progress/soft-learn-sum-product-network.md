## Plan
- SoftLearn in krrood on a weighted-rows base shared with LearnSPN (done)
- Benchmark method SoftLearnSumProductNetworkByValidation (done)
- Benchmark run LearnSPN vs SoftLearn on neem-4, results table in PR

## Done
- dbfcdaf8b7: SumProductNetworkLearning base, SoftLearn (weighted EM / soft k-means, weighted chi-square, weighted leaves), benchmark method; LearnSPN log-likelihoods unchanged vs main (max diff 0.0)
- Tests in tom-soft-learn-sum-product-network: 61 krrood, 94 circuit learning; krrood check clean
- Run started: /root/circuit-learning-results/soft-learn-dbfcdaf8b7 (+ .log)

## Next
- Apply /code-review medium --fix 90 findings, commit, push
- Watch run cost of SoftLearn (rows carried with tiny weights); add a weight cut-off only if needed
- Results table into PR description
