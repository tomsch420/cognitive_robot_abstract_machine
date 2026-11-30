## Plan
- Tests first: LearnSPN factorizes independent variables, clusters a mixture, normalizes, smooths leaves, rejects unsupported variables
- Port LearnSPN into learning/structure/learn_spn with paper-faithful hard incremental EM clustering and G-test
- Split BinnedMutualInformation into discretize + estimate-from-levels for reuse
- Benchmark method with validation grid search over lambda and p
- Benchmark on neem-4 against RAT-SPN and JPT; report in PR

## Done
- Draft PR #59, prototype located (fork branch circuit-learning-methods), paper read

## Next
- Write tests and the learner
