### eql-unstated-fields (fork PR tomsch420#86, upstream draft cram2#1220, plan structural-trial-campaigns)

Plan
- Cut from #76's tree merged with main; later parts' pieces left out
- User reviews cram2#1220

Done
- Review of cram2#1220 (2026-12-15) applied in b417fc6096, pushed 2a83eae385: draw renamed to generate; one UnstatedFieldTreatment (KEEP_DEFAULTS, FILL_EVERY_VALUE, FILL_EVERY_FIELD_AND_PART) replaces follows_optional_fields; StatedValue family; QueryBackend.state_fields_to_generate abstract (SteppedBackend forwards); HasExpression/OR hook; planner without isinstance; threads answered and resolved, review answered in a PR comment
- Stated values read collections by CollectionKind.ELEMENT_SEQUENCE; abstract-set fields reject list patterns
- Second review (Narenvasant, instructions from the user) in 3b17d4c969, pushed ef367952c4 with main merged: MisplacedEllipsis, AnyElementSequence removed, test names spelled out; 3 threads answered and resolved; exception-location thread left to the user (kept in exceptions.py)
- Tests at ef367952c4: krrood EQL 1999 passed; underspecified_knowledge + feature_extraction 267 passed; krrood check and pre-commit clean
- Worked on worktree branch, pushed to origin eql-unstated-fields (main checkout holds that branch)

Next
- Later parts rebasing on this: they still use draw names, follows_optional_fields and _create_attribute_match_and_resolve
- Not checked locally: coraplex, experiments, cramera_bridge tests, sdt test_gcs.py (ROS packages, coraplex ORM PlanExecutor) - run on neem-4
- User: discuss the api-break with the code owners before review is requested
