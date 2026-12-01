PR cram2#1118 (draft): sparse circuits by pruning and growing (Dang et al. 2022), plan item circuit-learning-methods / prune-and-grow.

Plan
- Port the prototype (fork branch circuit-learning-methods, learning/layered/pruning_and_growing.py) onto main's tensorized EM and HCLT: edge flows, eFlow pruning, growing (Algorithm 3), prune/grow/relearn loop with validation stop.
- Benchmark method PruningAndGrowingFromHiddenChowLiuTree in experiments.circuit_learning.
- Run the benchmark on neem-4, results table in the PR.

Done
- Bootstrap: branch prune-and-grow from main, draft PR 1118, item recorded in progress.
- Prototype results on neem-4: /raid/users/tom_sch/repos/cram-circuit-learning-results (nltcs test LL -6.05, plants -14.37, float32).

Next
- Library tests and port.
