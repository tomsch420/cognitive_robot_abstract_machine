PR cram2#1139 (draft): parts of mixed concrete subclasses in relational circuits, plan item structural-trial-campaigns / polymorphic-exchangeable-parts. Developed on neem-4 (tom-krrood-probabilistic, /root/polymorphic-parts, env /root/polymorphic-parts-env.sh).

Plan
- One template per concrete part class; counts as automatic statistics; grounding by class; causal endpoint for counts (done).
- ExchangeableRelation holds a WrappedField; WrappedField serialized (JSON) and stored (alternative mapping WrappedFieldMapping); krrood test interface builds on the models interface (done).

Done
- Up to 17244e7c51: implementation, review fixes, ExchangeableRelation(collection, part_classes), AggregationStatisticEndpoint.
- 897852ee87 WrappedFieldMapping replaces WrappedFieldType, as asked.
- b1eead944b ProbabilisticCircuitMapping: rx circuits stored as folded layered circuits, as asked; relational circuit database round trip tests pass. neem-4: 756 krrood, 2347 models, 102 downstream passed; format and check clean.

Next
- Separate bug PR if wanted: ORMatic fields_with_containers_to_restore reads properties a base class only annotates (circuits no longer hit it).
- Open: causal learning over several part classes; count name collisions across modules; process wide class diagram (dropped); branch is behind main.
