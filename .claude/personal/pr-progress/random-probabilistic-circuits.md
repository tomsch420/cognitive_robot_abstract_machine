### random-probabilistic-circuits (fork PR tomsch420#85, upstream draft cram2#1215)

Plan
- Benchmark methods for one XPC and the ensemble, grid search by validation within the training time
- Run the benchmark on neem-4 in `tom-random-probabilistic-circuits`, table in the PR

Done
- Shared discretization (ab7ac8291e); XPC learner and 25 tests (94d4f3e1ae); Strudel tests pass; krrood check clean
- Deviation recorded: structured decomposability holds with the Chow-Liu trees as input distributions, as in the paper
- Upstream draft open (new-feature, api-break)

Next
- Benchmark methods and their test
- User: discuss the api-break with the code owners before review is requested
