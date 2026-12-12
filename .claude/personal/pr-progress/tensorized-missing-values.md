## tensorized-missing-values (plan structural-trial-campaigns), tomsch420#82 (draft)

Plan:
- Part 1 of the #76 split, cut onto main: NaN-integrating input layers, encoded() keeping NaN, EventsOverVariables + marginal_log_likelihoods, EM known-row counting, shallow-copy marginal.

Done:
- Cut 9c6b469ffc; kickoff review (medium) fixes 3f0cb34991: unknown variables raise VariableNotInDistributionError in both implementations (log_likelihoods_under_marginals is the computation), likelihoods copied to host. Multivariate Gaussian NaN left out of scope (stated in the PR).
- neem-4: models 2534 passed, krrood 4092 passed (1 known env failure), krrood check clean.

Next:
- Merge this branch into structured-randomness so #76's tree carries the review fixes (tip-equals-#76 rule).
- Fork lacks the new-feature label: set by hand.
