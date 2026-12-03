PR cram2#1136 (draft): trials whose steps are a relational part, plan item structural-trial-campaigns / trial-records-with-steps.

Plan
- Library: TrialStep, TrialWithSteps, TrialStepAggregations in trials/steps.py (done).
- Mimic: throws with or without a wind up (done).
- Tests in test_trials.py, section "the steps of a trial" (done).

Done
- 8ed241d143 pushed: library, mimic, 7 tests. Locally green: test_underspecified_knowledge + test_feature_extraction 251, test_ormatic 388; pre-commit clean.
- Decision: one step class per behaviour (FeatureExtractor reads part features from the first part only).

Next
- Apply fixes from /code-review medium --fix 1136, push, report.
- Open (in PR): domain_knowledge tiers ignore step features; count_of_kind takes any Enum.
