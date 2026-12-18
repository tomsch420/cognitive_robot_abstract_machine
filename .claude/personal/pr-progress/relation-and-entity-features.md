Plan
- cram2#1241 (fork #89, branch relation-and-entity-features): apply the user's reviews as they come

Done
- Reviews 1 and 2 (2668334be1, 71166424fb, b80c5ecddd)
- f006f48544: FeatureDefinition replaces EntityFeatures and AggregationStatistic; EntityCandidates removed
- FeatureDefinition.symbolic_object; a9a3a42910: AggregationStatisticDescriptor public
- dbfec89628: LearnedFields unifies the extractor's field filters (to_dao left as it is, shared identity keys made from_dao 10 % slower)
- c7e009808c: the implies operator moved to cram2#1257
- Container at dbfec89628: krrood 4226, krrood_probabilistic_models 2676, experiments 546 passed; at c7e009808c 61 feature and ORM tests passed, the EQL files are those of f006f48544
- 1ba7cd46e1: the keyword-only to_dao moved to cram2#1259, 55 files left
- 13a32cdd42: main merged after #1259, own uses renamed, krrood tests pass
- 6ca0a09c2a: associations with delegation moved to cram2#1260 and merged back
- fe550e11d4: main merged after #1260 merged; nearest_bound_class, FeatureDefinition.family_root, two aggregation tests on an open base; 1051 + 2718 passed
- 0019cde93d: Conversion and shared access path values split to cram2#1264 and merged back with newer main; 1020 passed

Next
- Once #1257 is merged: merge main and add a test that a drawn step chooses a gripper by its features through >> (it was test_a_step_of_a_plan_chooses_the_object_whose_features_fit in dbfec89628)
- relational-structure-queries has to apply >> to drawn steps and replace EntityCandidates (plan note offered to the user, not answered)
- Once #1264 is merged: merge main
- Possible later split: domain object choice (DomainObjectChoice and the truncation helpers) after #1241
- User: discuss the api-break with the code owners before review is requested
