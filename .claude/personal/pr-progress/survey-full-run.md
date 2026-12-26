## Plan
- Fix what the runs of the survey protocol expose, run everything on neem-4, tables for the paper

## Done
- Uniform leaves, host evaluation speed, ensemble time, memory probe; code review applied
- #104 and #108 merged; the tests of circuit_learning_test pass
- First full run stopped before it finished; results kept in /root/circuit-learning-results/survey, older ones in survey-before-shared-time
- Approved rule: up to 0.1 % of the rows without density is still ranked normally

## Next
- The user decides on the presentation of the results, the training limit and threadpoolctl
- Apply the 0.1 % rule in the selection and the analysis
- Start the new run from a new frozen copy only after the user has reviewed the paper
