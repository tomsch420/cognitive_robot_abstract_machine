**Plan**
- LearnPSDD in krrood and benchmark method LearnPSDD (implemented, sped up)
- Benchmark run on neem-4 in tom-learn-psdd; results table in PR #95

**Done**
- Implemented bf3d712a84; review fixes 4b482a7fc2; profiling speed-up 7b5a7a63ab (incremental flows, clone subsets scored together; folded circuits measured and rejected)
- At 7b5a7a63ab: learning suite 396 passed, circuit learning 100 passed, krrood check clean (tom-learn-psdd, /root/learn-psdd-review)
- Benchmark run at 4b482a7fc2 going: /root/circuit-learning-results/learn-psdd-4b482a7fc2 (predates the speed-up)

**Next**
- Add the run's results table to the PR description when it finishes
- Decide with the user whether to rerun LearnPSDD at 7b5a7a63ab
