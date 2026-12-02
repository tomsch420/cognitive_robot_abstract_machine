PR cram2#1124 (draft): sampling, truncation and conditioning on any array backend, plan item circuit-learning-methods / structural-queries-any-backend.

Plan
- Version A2 (host round trip, parameters back through DLPack) is the one kept; B (native) is not part of the PR.
- PR description holds the A2 results table on 6 circuits x 6 settings and the decision.
- Wait for CI on cba9889783; then ask the developer whether the PR is ready.

Done
- A2 on the branch: ArrayStorage (ArrayLibrary, Device, FloatingPointType enums in the library), ComputationSetting builds on it; review comments replied and resolved.
- Code review fixes (15099f1b8f) and CI fix for integer parameters after truncation (211182489f); main merged (cba9889783). On neem-4: 1143 tensorized, 43 experiments, 275 feature extraction + causal tests pass; krrood check clean.
- Suite finished (/root/sq-results/a-a2-b.csv in tom-probabilistic-experiments-ros); results and decision in the PR description.

Next
- CI on cba9889783. The coraplex job failed once on 211182489f with a simulated time limit in test_nodes_beside_statements_are_part_of_their_trial (main passes; coraplex does not use the changed code); rerun requested.
- Open with the developer: ArrayStorage keeps only the kind of device (cuda:1 comes back on cuda:0).
- Benchmark belief prototypes (scratchpad benchmark_belief.py, benchmark_belief_relational.py) belong to a separate plan item if kept.
