## Plan
- Benchmark run LearnSPN vs SoftLearn on neem-4, results table in PR
- Decide stopping rule (minimum share) only if large datasets blow up; needs user OK (deviation)

## Done
- dbfcdaf8b7 + 477d011046 pushed: SumProductNetworkLearning base, SoftLearn (weighted EM / soft k-means, Pearson chi-square, weighted leaves), benchmark method; review fixes (distinct k-means init, direct Pearson)
- Tests green in tom-soft-learn-sum-product-network; krrood check clean; LearnSPN unchanged vs main
- Clean run started: /root/circuit-learning-results/soft-learn-477d011046 (+ .log); discarded mixed-code run soft-learn-discarded-dbfcdaf8b7

## Next
- When the run finishes: results table into PR description
- Don't sync edits into /opt/cram while the run is going (the run imports it live)
