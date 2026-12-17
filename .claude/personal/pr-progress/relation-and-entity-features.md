Plan
- cram2#1241 (fork #89, branch relation-and-entity-features): apply the user's reviews as they come

Done
- Review 1 (2668334be1); GripperStateConfigurationMapping removed (36b3a601da); entity features as derived associations (71166424fb)
- Review 2 (b80c5ecddd): AssociationFieldNotDeclaredError; AlternativeMapping on SubClassSafeGeneric; helper to_dao keyword-only with all callers; points are VariableMaps; PR description updated
- Tests at b80c5ecddd: krrood_test 4199, krrood_probabilistic_models_test 2676 passed; giskardpy/sdt failures checked against main or missing packages; krrood check + pre-commit clean

Next
- User answers two open threads: AggregationStatistic as a DerivedAssociation in a separate PR?; FeatureValuesOfObjects.values stays a list of raw values?
- CI at b80c5ecddd not read yet; coraplex and experiments tests could not run locally
- User: discuss the api-break with the code owners before review is requested
