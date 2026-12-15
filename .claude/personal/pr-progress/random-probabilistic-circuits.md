### random-probabilistic-circuits (PR tomsch420#85)

Plan
- Share the discretization: `structure/variable_states.py` (done locally, not yet committed)
- XPC learner `structure/extremely_randomized_circuit/` (first draft written, untested), then its tests
- Benchmark methods for one XPC and the ensemble, grid search by validation
- Run on neem-4 in `tom-random-probabilistic-circuits`

Done
- Read the paper and DeeProb-kit's code; decisions and deviations in the PR description
- Branch and draft PR open
- Container `tom-random-probabilistic-circuits` set up; all 7 ORM interfaces generate there

Next
- Write the XPC tests, run them and the Strudel tests in the container, commit
