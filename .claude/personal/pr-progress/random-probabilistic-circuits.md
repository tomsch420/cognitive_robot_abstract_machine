### random-probabilistic-circuits (fork PR tomsch420#85, upstream draft cram2#1215)

Plan
- Benchmark methods for one XPC and the ensemble, grid search by validation within the training time
- Run the benchmark on neem-4 in `tom-random-probabilistic-circuits`, table in the PR

Done
- XPC on the shared region graph (BipartiteRegionGraph from RegionGraph), compiled straight to layers via ChowLiuTree.build_layers (b8ea441774); XPC graph grows itself, RAT-SPN halving and node layers off the shared nodes (26698fd4c7)
- Tests: 372 krrood-probabilistic-models + 57 circuit learning benchmark pass in the container; krrood check clean
- Deviation recorded: structured decomposability holds with the Chow-Liu trees as input distributions

Next
- Benchmark methods and their test
- User: discuss the api-break with the code owners before review is requested
