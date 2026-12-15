### circuit-ensembles (fork PR tomsch420#87, upstream draft cram2#1227, plan circuit-learning-survey)

Plan
- experiments only: BaggedEnsemble, BoostedEnsemble (row weights capped, training time shared among components) over any BenchmarkMethod; registered over JPT, HCLT, LearnSPN, Strudel
- neem-4 container tom-circuit-ensembles (44g cap): tests with xdist, benchmark with 8 core shares

Done
- f35847b5ea: review of cram2#1227 applied (fields renamed method_seed_sequence / row_selection_seed_sequence; ComponentTrainingTimes shares the training time); threads answered and resolved; 72 harness tests pass, krrood check clean
- Earlier: code review fixes, BenchmarkDataset.variables cached, small profiled benchmark, Speed section
- Full benchmark restarted with 8 shares into /root/circuit-learning-results/circuit-ensembles (earlier runs kept as circuit-ensembles-unshared-time, -uncapped-boosting)

Next
- When the run ends: results table in both descriptions
- Open: JPT and LearnSPN ignore time limits, so their ensembles still take components x as long
- Open for the user: 10 components default, weight cap 100, wrapped methods, component count on validation
