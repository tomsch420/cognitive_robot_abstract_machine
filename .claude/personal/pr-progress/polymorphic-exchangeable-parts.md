PR cram2#1139 (draft): parts of mixed concrete subclasses in relational circuits, plan item structural-trial-campaigns / polymorphic-exchangeable-parts. Developed on neem-4 (tom-krrood-probabilistic, /root/polymorphic-parts, env /root/polymorphic-parts-env.sh).

Plan
- One template per concrete part class; counts as automatic statistics; grounding by class; causal endpoint for counts (done).
- ExchangeableRelation holds a WrappedField; WrappedField serialized (JSON) and stored (alternative mapping WrappedFieldMapping); krrood test interface builds on the models interface (done).

Done
- Up to 17244e7c51: implementation, review fixes, ExchangeableRelation(collection, part_classes), AggregationStatisticEndpoint.
- 897852ee87 WrappedFieldMapping replaces WrappedFieldType, as asked.
- e5de781a6d database round trip tests for relational circuits (rx and layered), strict xfail. neem-4: 186 feature extraction passed, 7 xfailed; 647 ORM, serializer, feature extraction passed; format and check clean.

Next
- Ask the user: separate bug PR for ORMatic restoring the annotated variables property (tried on neem-4: restrict fields_with_containers_to_restore to dataclass fields; layered relational circuits then round trip). Then drop the strict xfails.
- Missing feature: storing the graph of an rx ProbabilisticCircuit, the default class circuit.
- Open: causal learning over several part classes; count name collisions across modules; process wide class diagram (dropped).
