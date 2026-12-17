Plan
- Block edges only in grid and host (done)
- Comparison with cirkit on the GPU (done, table in PR #91)

Done
- 3a7f99ffd4 block edges; d2c52c6355 merges the torch table fix (#92, cram2#1249)
- Benchmark paused 2026-12-17 after the first setting trainings and part of the queries, at the user's request to conclude
- cirkit timed on GPU for all 14 datasets; ours timed on GPU (jax, torch float32) with QueryMeasurement.likelihood_speed; table and conclusions in the PR description

Next
- Optional: resume the runner for torch and CPU trainings
- Drop the #92 merge from the diff once it lands on main
