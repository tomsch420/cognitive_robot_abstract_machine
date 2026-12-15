### circuit-ensembles (fork PR tomsch420#87, plan circuit-learning-survey)

Plan
- experiments only: BaggedEnsemble, BoostedEnsemble (Rosset and Segal, row weights capped) over any BenchmarkMethod, via LayeredProbabilisticCircuit.mixture_of; registered over JPT, HCLT, LearnSPN, Strudel
- neem-4 container tom-circuit-ensembles: tests with xdist, benchmark with 16 core shares

Done
- 901ec86990 pushed with the code review's fixes (row weight cap, names derived in the enum, UnnamedEnsembleError); 70 harness tests pass in the container, krrood check clean
- Benchmark run restarted 2026-12-15 after the fix, output /root/circuit-learning-results/circuit-ensembles (old run kept as circuit-ensembles-uncapped-boosting)

Next
- When the run ends: table of each ensemble next to its single method in the PR description
- Open for the user: 10 components default, weight cap 100, which methods are wrapped, component count chosen on validation or fixed
