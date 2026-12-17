Plan
- cram2#1241 (fork #89, branch relation-and-entity-features): apply the user's reviews as they come

Done
- Reviews 1 and 2 (2668334be1, 71166424fb, b80c5ecddd)
- f006f48544: FeatureDefinition replaces EntityFeatures and AggregationStatistic; EntityCandidates removed
- 211481a6be: EQL implies operator (>>); HasType >> in_/contains on a literal collection gives generated parts their domain
- 84b51abd01: experiments tests use described_object; a9a3a42910: AggregationStatisticDescriptor public
- dbfec89628: LearnedFields unifies the extractor's field filters; to_dao left as it is (shared identity keys made from_dao 10 % slower)
- Full container run at f006f48544 read; failures left after the fixes: no MongoDB (robokudo), no display (physics_simulators), mock robot start (giskardpy), a crashed worker (sdt, passes locally), undeclared members (version_test, in packages this PR does not touch), slow cramph scale tests
- Tests at dbfec89628: test_feature_extraction 226, test_ormatic 396, experiments causal and shelf 32 passed

Next
- Read the container rerun at dbfec89628 (krrood, krrood_probabilistic_models, experiments; logs /work/logs/new_*.log)
- relational-structure-queries has to apply >> to drawn steps and replace EntityCandidates (plan note offered to the user, not answered)
- User: discuss the api-break with the code owners before review is requested
