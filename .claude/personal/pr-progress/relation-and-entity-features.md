Plan
- cram2#1241 (fork #89, branch relation-and-entity-features): apply the user's reviews as they come

Done
- Reviews 1 and 2 (2668334be1, 71166424fb, b80c5ecddd)
- f006f48544: FeatureDefinition replaces EntityFeatures and AggregationStatistic; EntityCandidates removed
- FeatureDefinition.symbolic_object (2e965e569f)
- 211481a6be: EQL implies operator (>>) replaces domain_if_present; HasType >> in_/contains on a literal collection gives generated parts their domain
- 84b51abd01: experiments tests use described_object (9 failures of the container run at f006f48544)
- Tests at 211481a6be: test_eql, test_feature_extraction, test_underspecified_knowledge, test_eql_rdr, test_ormatic/test_eql 2162 passed; causal_reasoning_test and shelf aggregations 32 passed at 84b51abd01

Next
- Read the rest of the container run of f006f48544 (giskardpy onwards, logs in /work/logs), then pull the branch there and rerun krrood, krrood_probabilistic_models and experiments
- User: discuss the api-break with the code owners before review is requested
