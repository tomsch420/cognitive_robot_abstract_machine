Plan
- Base main: cram2#1220 merged (b4e9cca16f); fork main fast-forwarded, #89 retargeted to main
- Cut from #76's tree; positions/successions, structure distribution, drawing through mappings and entity choice for parts left to later parts

Done
- 2435accf2d: CollectionAssociation rename, one-part relations, mixin/mapped/type features, EntityFeatures/EntityCandidates, backend entity choice for single fields, sdt WorldEntityCandidates + GripperStateConfigurationMapping, access-path caching; tests
- Tests at 2435accf2d: krrood_test 209+1862+2108, probabilistic_models 2622 passed; sdt new tests 13 passed; test_orm 2 env failures; krrood check, pre-commit clean
- PR #89 description, plan record, issue 65 announcement
- cram2#1241 opened at 4c50f19a07, marked ready for review; the developer accepted the API break
- 4c50f19a07: main merged; 2001 + 2643 tests passed, krrood check clean
- 88c8fe198d: second review's fixes (optional type[X] fields, distribution entity features) with tests; 2004 passed
- 6dd161a61a: review fixes (one-part None, missing enum values, mapping class hint) with tests; 672 passed

Next
- User: 10 open review findings listed in the PR descriptions (#89, cram2#1241)
- Local coraplex ORM generation fails (PlanExecutor), also without the sdt changes: CI decides
