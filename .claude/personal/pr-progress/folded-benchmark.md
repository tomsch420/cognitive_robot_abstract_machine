Plan
- Block edges only in grid and host (done, 3a7f99ffd4)
- RAT-SPN gradient descent baseline on neem-4 tom-folded-benchmark, all datasets, jax/torch settings, block edges
- cirkit RAT-SPN timed on CUDA by /root/cirkit-comparison/time_cirkit.py in its own venv, after the runner ends
- Comparison table (likelihood rows/s, first call incl. compile, epoch time) into PR #91

Done
- 3a7f99ffd4: grid and host store block edges; tests in test_settings.py; 93 circuit_learning tests pass in the container; pre-commit and krrood check clean
- Decided by the developer: block edges only; cirkit outside the repo (GPLv3, scipy~=1.14 pin, torch only)
- Benchmark started 2026-12-17; cirkit GPU run queued (after_benchmark.sh)
- Kickoff code review (medium) of PR #91: no findings

- PR #92 (bug): torch dense table size; merged into this branch at d2c52c6355; benchmark restarted on it 2026-12-17, failed nltcs torch record removed

Next
- Check the torch trainings finish now
- Read results.sqlite and cirkit-gpu.csv once both finish, write the table into the PR description
