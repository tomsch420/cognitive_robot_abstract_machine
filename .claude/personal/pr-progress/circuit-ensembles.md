### circuit-ensembles (fork PR tomsch420#87, plan circuit-learning-survey)

Plan
- experiments only: BaggedEnsemble, BoostedEnsemble (Rosset and Segal) over any BenchmarkMethod, via LayeredProbabilisticCircuit.mixture_of; registered over JPT, HCLT, LearnSPN, Strudel
- neem-4 container tom-circuit-ensembles: tests with xdist, benchmark with 16 core shares

Done
- 3968feb93d + docstring fix pushed; 68 harness tests pass in the container (11 ensemble tests), krrood check/format clean
- Benchmark run started 2026-12-15 16:20 in tom-circuit-ensembles, output /root/circuit-learning-results/circuit-ensembles

Next
- Code review (plan.kickoff_review), push fixes
- When the run ends: table of each ensemble next to its single method in the PR description
- Open for the user: 10 components default, which methods are wrapped, component count chosen on validation or fixed
