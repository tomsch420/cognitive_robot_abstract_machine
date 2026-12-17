Plan
- cram2#1241 (fork #89, branch relation-and-entity-features): apply the user's reviews as they come

Done
- Reviews 1 and 2 (2668334be1, 71166424fb, b80c5ecddd)
- f006f48544: FeatureDefinition replaces EntityFeatures and AggregationStatistic; EntityCandidates removed
- 2e965e569f: domain_if_present in a pattern's where; FeatureDefinition.symbolic_object
- ROS packages installed on the host (user's OK): every ORM interface builds, sdt test_specifications and test_orm pass locally
- Tests: EQL + feature extraction 2024 passed before 2e965e569f was committed; coraplex 1225 passed at f006f48544 in the container cram-tests-1241

Next
- Read the rest of the container run of f006f48544 (logs in /work/logs), then pull 2e965e569f there and rerun krrood and krrood_probabilistic_models
- User: discuss the api-break with the code owners before review is requested
