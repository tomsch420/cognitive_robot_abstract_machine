Plan
- cram2#1241 (fork #89, branch relation-and-entity-features): apply the user's reviews as they come

Done
- cram2/main merged in (bd68f965d5)
- Review 1 (2668334be1): EntityFeatures are dataclass fields derived by from_instance, read through the new EQL Conversion step; EntityFeature removed; sdt world_entity_features.py and its test removed
- Tests at 2668334be1: krrood feature_extraction+eql+underspecified 2007 passed, krrood_probabilistic_models_test 2676 passed; krrood check --since cram2/main and pre-commit clean
- PR description updated; 6 threads replied and resolved
- 36b3a601da: GripperStateConfigurationMapping, state_type and their tests removed at the user's request; this PR no longer touches semantic_digital_twin

Next
- "type this as Any" thread left open (its file was removed); user decides
- CI at 36b3a601da not read yet
- User: discuss the api-break with the code owners before review is requested
