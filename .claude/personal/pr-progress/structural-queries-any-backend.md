PR cram2#1124 (draft): sampling, truncation and conditioning on any array backend, plan item circuit-learning-methods / structural-queries-any-backend.

Plan
- Versions (developer: "try different versions and see which performs best"):
  A host round trip (5df08dcac1); A2 = A + DLPack placement (2296fd63c6); B native truncation/conditioning, local branch structural-queries-native (ededfacdd2, not pushed).
- Suite A/A2/B, 20 repetitions, 6 stored circuits x numpy/jax/torch CPU + jax/torch GPU: running in tom-probabilistic-experiments-ros, output /root/sq-results/a-a2-b.csv (harness /root/sq_bench.py, /root/sq_suite.sh, trees /root/sq-a, sq-a2, sq-b).
- Keep the fastest per query on the PR branch, results table and decision into the PR description.

Done
- Backend tests (test_layered_probabilistic_circuit.py, structural queries on every backend) and the benchmark measuring structural queries in every setting (afc109f4a0), pushed.
- A vs A2 partial: jax.numpy.asarray compiles per shape (16-20 ms); DLPack placement cuts jax truncation 5-fold (gas: 176 -> 33 ms CPU, 220 -> 56 ms GPU); numpy and torch unchanged.
- B passes all 1118 tensorized tests.
- Review comments (device enum, typed float type, name): ArrayPlacement -> ArrayStorage with ArrayLibrary/Device/FloatingPointType, enums moved into the library, ComputationSetting subclasses it (37ecb91cba, pushed, threads replied and resolved). 1129 tensorized + 43 experiments tests pass, krrood check clean.
- Code review (medium): fixes 15099f1b8f, pushed (restore storage when a query raises, from_array returns ArrayStorage, test docstrings); 1132 tensorized + 43 experiments pass, check clean. Left to the developer: ArrayStorage keeps only the kind of device (cuda:1 comes back on cuda:0, mps read as GPU, TPU unsupported).

Next
- Read the suite, decide, push the winner (if B: rebase it onto 37ecb91cba, ArrayStorage.stored_copy), update the description; then krrood check and the review step.
