### random-probabilistic-circuits (PR tomsch420#85)

Plan
- Move the discretization out of `strudel.py` into `structure/variable_states.py`, so Strudel and XPC share it
- Write XPC tests, then the random region graph, leaves, determinism, SD vtree and ensemble
- Add benchmark methods for one XPC and the ensemble, with a grid search by validation
- Run on neem-4 in the dedicated container `tom-random-probabilistic-circuits`

Done
- Read the paper and DeeProb-kit's code; recorded the decisions and deviations in the PR description
- Opened the branch and the draft PR

Next
- Create the neem-4 container, then the discretization refactor (tests first)
