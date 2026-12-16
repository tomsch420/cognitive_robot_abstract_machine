Plan
- Base eql-unstated-fields (#86, cram2#1220) as the developer asked, not random-events-groundwork (merged as cram2#1204)
- Cut from #76's tree; positions/successions, structure distribution, drawing through mappings and entity choice for parts left to later parts

Done
- 2435accf2d: CollectionAssociation rename, one-part relations, mixin/mapped/type features, EntityFeatures/EntityCandidates, backend entity choice for single fields, sdt WorldEntityCandidates + GripperStateConfigurationMapping, access-path caching; tests
- Tests at 2435accf2d: krrood_test 209+1862+2108, probabilistic_models 2622 passed; sdt new tests 13 passed; test_orm 2 env failures; krrood check, pre-commit clean
- PR #89 description, plan record, issue 65 announcement
- 6dd161a61a: review fixes (one-part None, missing enum values, mapping class hint) with tests; 672 passed

Next
- User: 4 open review findings in the PR description (causal endpoints for entity features, entity_features of Dict/Causal registries, aggregation lookup on mapped owners, type[X] | None)
- Local coraplex ORM generation fails (PlanExecutor), also without the sdt changes: CI decides
- User: labels api-break, new-feature (fork lacks them); discuss the api-break with code owners before review
