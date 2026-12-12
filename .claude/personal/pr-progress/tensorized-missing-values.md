## tensorized-missing-values (plan structural-trial-campaigns), tomsch420#82 (draft)

Plan:
- Cut from #76's tree onto main: NaN-integrating input layers, encoded() keeping NaN, EventsOverVariables + marginal_log_likelihoods (layered one-pass override), QueryCache.known_rows + EM known-row counting, shallow-copy marginal; their tests.
- Leave folds_layers, RowKernelMixture Dirac, marginal_log_likelihood(point), empty-point conditioning to later parts.
- Test on neem-4 (models suite), check, push, kickoff review.

Done:
- Branch, draft PR #82, plan item recorded.

Next:
- Cut the hunks and tests; run test_tensorized on neem-4.
- Fork lacks the new-feature label: set by hand.
