### eql-unstated-fields (fork PR tomsch420#86, upstream draft cram2#1220, plan structural-trial-campaigns)

Plan
- Cut from #76's tree merged with main; later parts' pieces left out
- Reviews of cram2#1220 applied as the user directs in thread replies

Done
- Reviews 1 and 2 applied (generate naming, StatedValue family, one UnstatedFieldTreatment, MisplacedEllipsis, CollectionKind)
- Review 3 (bass, user's instructions 2026-12-16) in 2630f64d0c with main merged: FactoryParameter (from WrappedField) replaces UnstatedField and Match/AttributeMatch field helpers; ... allowed on required fields; OVERWRITE_DEFAULTS; a(X) without (); boolean attributes said as predicates; OwnedPayload; tests deduplicated; 28 threads resolved
- Set patterns as bipartite matching (ExistsDistinctElements, user asked 2026-12-16) in a6fb5f54c0; every thread of review 3 resolved
- StatedValue family to stated_values.py; WrappedField implements FactoryParameter (moved to krrood-core) in 3bb8d05c9a; factory parameters on HasFactoryAndKwargs, ClassDiagram.find_field in 86e36cbddf; accepts_keyword removed (user, 2026-12-16) in a8061a2f53; find_field keeps its ParseError fallback (user)
- Tests at 2630f64d0c: krrood 2265 + 1890 passed; cramph statechart + sdt orm/annotations 1493 passed (58 env failures: iai_objects, iai_kitchen, psycopg2); krrood check and pre-commit clean

Next
- Watch CI at a8061a2f53
- Later parts rebasing on this: draw names, follows_optional_fields, UnstatedField, FILL_EVERY_VALUE
- User: discuss the api-break with the code owners before review is requested
