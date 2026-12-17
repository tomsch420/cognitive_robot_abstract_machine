Plan
- cram2#1241 (fork #89, branch relation-and-entity-features): apply the user's reviews as they come

Done
- Reviews 1 and 2 (2668334be1, 71166424fb, b80c5ecddd): derived associations, to_dao keyword-only, AlternativeMapping on SubClassSafeGeneric
- f006f48544: FeatureDefinition (name chosen by the user) replaces EntityFeatures and AggregationStatistic: added features, aggregation statistics, excluded_features; EntityCandidates removed, a variable's domain decides the choice; PR description and threads updated
- Test container cram-tests-1241 from the CI image, with every ROS package; logs in /work/logs

Next
- Read the full test run of f006f48544 in the container (all libraries, then slow tests); compare failures with main
- Later parts that draw whole plans have to state the domains of unstated fields themselves
- User: discuss the api-break with the code owners before review is requested
