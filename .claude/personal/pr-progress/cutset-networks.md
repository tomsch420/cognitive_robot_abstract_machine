## cutset-networks (fork PR #88)

### Plan
- krrood cutset_network package + experiments methods (done, 333138df24)
- code review (medium --fix), push fixes
- benchmark run of the 5 new methods, results table into the PR description

### Done
- krrood: WeightedStates, ChowLiuLeaf/OrNode, CutsetNetworkLearning (info gain, 10 rows / 0.01 entropy, 1-Laplace, row weights), ReducedErrorPruning, MixtureOfCutsetNetworks
- experiments: CutsetNetworkByStoppedSplitting, CutsetNetworkByReducedErrorPruning, MixtureOfCutsetNetworksByExpectationMaximization (grid 5/10/20/40, <=100 EM epochs, smoothing 1), bagging + boosting; TrainedByExpectationMaximizationPhases base shared with HCLT
- tests: 18 krrood + 9 benchmark new; suites green in tom-cutset-networks (81 circuit learning, 307 krrood learning); krrood check clean
- benchmark run started 2026-12-16 in tom-cutset-networks: /root/circuit-learning-results/cutset-networks (+ .log), 8 core shares, first settings, no GPU

### Next
- review fixes; read results.sqlite when the run ends and add the table (compare with HCLT from the circuit-ensembles run)
