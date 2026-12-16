Plan
- Cut from #76's tree merged with main; later parts' pieces left out
- Reviews of cram2#1220 applied as the user directs in thread replies

Done
- Reviews 1 to 3 applied (generate naming, StatedValue family, one UnstatedFieldTreatment, MisplacedEllipsis, FactoryParameter, OVERWRITE_DEFAULTS, OwnedPayload)
- Bipartite set matching (a6fb5f54c0); stated_values.py, WrappedField a FactoryParameter (3bb8d05c9a); _factory_parameters_ on HasFactoryAndKwargs, ClassDiagram.find_field (86e36cbddf); accepts_keyword removed (a8061a2f53)
- de91ef7447: AnnotatedParameter reads its annotation lazily (fixes experiments confidence_aware_eql CI failure at a8061a2f53); Sequence/AbstractSet typing for pattern elements (thread resolved)
- Tests at de91ef7447: test/krrood_test 2047 + 2113 passed; krrood check and pre-commit clean

Next
- Watch CI at de91ef7447
- Later parts rebasing on this: draw names, follows_optional_fields, UnstatedField, FILL_EVERY_VALUE
- User: discuss the api-break with the code owners before review is requested
