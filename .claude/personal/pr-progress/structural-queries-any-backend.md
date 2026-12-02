PR cram2#1124 (draft): sampling, truncation and conditioning on any array backend, plan item circuit-learning-methods / structural-queries-any-backend.

Plan
- Tests: every structural query of a jax/torch circuit returns that backend (namespace, device, float type) and agrees with numpy.
- Version A: host round trip (numpy query, result converted back).
- Version B: native numerics for truncation and conditioning, structure on the host.
- Benchmark A vs B on neem-4 (truncation 5 to 100 sets, conditioning, sampling; jax/torch, CPU/GPU); keep the faster per query (developer: "try different versions and see which performs best").

Done
- Kickoff: branch from main (no prior work existed on neem-4), draft PR opened.
- Probe on main with the check removed: sample/support/simplify/marginal/folded run but return numpy; truncation fails (in place writes on jax, .copy() on torch); conditioning fails (mixed namespaces).
- Test tree on neem-4: tom-krrood-probabilistic /root/structural-queries, env /root/structural-queries-env.sh (jax CUDA fails there: error 303, CPU only).

Next
- Write the backend tests, then version A.
