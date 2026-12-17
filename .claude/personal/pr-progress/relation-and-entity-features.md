Plan
- cram2#1241 (fork #89, branch relation-and-entity-features): apply the user's reviews as they come

Done
- Review 1 (2668334be1); GripperStateConfigurationMapping removed (36b3a601da)
- 71166424fb: DataclassAssociationWithDelegation + DerivedAssociation (core), Role on it; OneClassPerDomainClass shared by AlternativeMapping, AggregationStatistic, EntityFeatures; EntityFeatures(entity) discovered, entity_features parameter gone; to_dao(stored_alongside=...); exceptions renamed (user approved)
- Tests at 71166424fb: krrood_test 2746 + 1453 passed, krrood_probabilistic_models_test 2676 passed, sdt orm/annotations/robots 764 passed (failures only missing ROS resources / psycopg2); krrood check + pre-commit clean; PR description updated

Next
- "type this as Any" thread still open (its file was removed); user decides
- CI at 71166424fb not read yet
- User: discuss the api-break with the code owners before review is requested
