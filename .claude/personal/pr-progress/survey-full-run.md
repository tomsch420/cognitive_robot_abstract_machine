## Plan
- Fix what the runs of the survey protocol expose, run everything on neem-4, tables for the paper

## Done
- Uniform leaves, host evaluation speed, ensemble time, memory probe; code review applied
- #104 and #108 merged; the tests of circuit_learning_test pass
- First full run stopped before it finished; results kept in /root/circuit-learning-results/survey, older ones in survey-before-shared-time
- Up to 0.1 % of the rows without density is still ranked normally, in the selection and the ranks
- Every method trains to its own stopping rule, capped at four hours (hard stop after five)
- Presentation chosen: heatmap of all methods, in the paper

## Next
- Convergence never ends a training whose loss stays infinite (seen in pruning and growing on Plants); the user decides on the rule
- The user decides on the scope of the run (time until the deadline) and threadpoolctl
- Start the new run from a new frozen copy only after the user has reviewed the paper
