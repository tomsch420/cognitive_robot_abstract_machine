PR cram2#1136 (draft): trials whose steps are a relational part, plan item structural-trial-campaigns / trial-records-with-steps.

Plan
- Library: TrialStep (kind enum, position), TrialWithSteps (steps relation), TrialStepAggregations (step count, count_of_kind) in trials/records.py.
- Mimic: throws with or without a wind up step in test/krrood_test/dataset/throwing_trials.py; ORM classes added in conftest.
- Tests first: round trip through the database, circuit fits with a steps template and the counts, wind up raises the probability of success.

Done
- Branch, draft PR, plan record. Decision: one step class per behaviour (FeatureExtractor reads part features from the first part only).

Next
- Write the failing tests, then the library.
