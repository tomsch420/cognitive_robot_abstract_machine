**Plan**
- LearnPSDD in krrood (vtree, PSDD with partial copy, split/clone with exact simulation, greedy search) and benchmark method LearnPSDD
- Benchmark run on neem-4 in tom-learn-psdd; results table in PR #95

**Done**
- Implemented and pushed bf3d712a84; 27 krrood + 3 benchmark tests, learning suite (390) and circuit learning suite (100) pass; krrood check clean
- NLTCS probe: test LL -6.049 (paper -6.03)
- Benchmark run started: /root/circuit-learning-results/learn-psdd-bf3d712a84 (LearnPSDD + Strudel)

**Next**
- Kickoff code review (medium --fix) fixes, test them outside /opt/cram while the run goes
- Add the run's results table to the PR description
