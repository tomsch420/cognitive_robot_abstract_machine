### circuit-ensembles (fork PR tomsch420#87, upstream draft cram2#1227, plan circuit-learning-survey)

Plan
- experiments only: BaggedEnsemble, BoostedEnsemble (row weights capped) over any BenchmarkMethod; registered over JPT, HCLT, LearnSPN, Strudel
- neem-4 container tom-circuit-ensembles (memory cap lowered to 44g): tests with xdist, benchmark with 16 core shares

Done
- a3d7fcf003 pushed: code review fixes, BenchmarkDataset.variables cached (JPT ensembles about 2x faster); 70 harness tests pass, krrood check clean
- Upstream draft cram2#1227 opened, label new-feature; small profiled benchmark in /root/ensemble-bench/{before,after}, Speed section in both descriptions
- Full benchmark run going: /root/circuit-learning-results/circuit-ensembles

Next
- When the run ends: results table in both descriptions
- Not done (changes the method interface): share rows_per_step memory probe between components, parallel bagged components
- Open for the user: 10 components default, weight cap 100, wrapped methods, component count on validation
