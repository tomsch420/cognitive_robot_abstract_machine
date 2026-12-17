Plan (approved 2026-12-17, all in cram2#1241)
- core: DataclassAssociationWithDelegation[T] (delegation, declared-field writes, generic param); Role builds on it; DerivedAssociation[T] adds from_instance
- core: one lookup "one class per domain class" (MRO, raises on two claimants) used by get_alternative_mapping, get_aggregation_class, EntityFeatures.of_class
- probabilistic: EntityFeatures(DerivedAssociation) with field entity; discovered, entity_features parameter removed everywhere
- ormatic: to_dao(stored_alongside=(families...)) stores each object's derived association, held in memory on its DAO and added on flush
- tests, krrood check, pre-commit, PR description, replies

Done
- Review 1 (2668334be1), GripperStateConfigurationMapping removed (36b3a601da)

Next
- core base class
