PR cram2#1139 (draft): parts of mixed concrete subclasses in relational circuits, plan item structural-trial-campaigns / polymorphic-exchangeable-parts. Developed on neem-4 (tom-krrood-probabilistic, /root/polymorphic-parts, env /root/polymorphic-parts-env.sh).

Plan
- One template per concrete part class; counts as automatic statistics; grounding by class; causal endpoint for counts (done).
- ExchangeableRelation holds a WrappedField; WrappedField serialized (JSON) and stored (alternative mapping WrappedFieldMapping); krrood test interface builds on the models interface (done).

Done
- Up to 17244e7c51: implementation, review fixes, ExchangeableRelation(collection, part_classes), AggregationStatisticEndpoint.
- 897852ee87 WrappedFieldMapping replaces WrappedFieldType, as asked.
- b1eead944b ProbabilisticCircuitMapping: rx circuits stored as folded layered circuits, as asked; relational circuit database round trip tests pass. neem-4: 756 krrood, 2347 models, 102 downstream passed; format and check clean.
- f9851a1a0e ORMatic restores containers of dataclass fields only; 7f3580e1cb ProbabilisticModel is an Interface. neem-4: 758 krrood, 2347 models, 102 downstream passed. User reviews the fix.
- 5cfe131ac8 review threads: WrappedField generic, ExchangeableRelation(Association) from a class diagram of owner and collection element classes. 193 feature extraction passed; full suites were running, NOT formatted or checked.

Next
- Read the suite logs on neem-4 (/root/a2.log krrood, a3.log models, a4.log downstream; regen.log), then krrood format + check, fix, push.
- Replied on the 3 review threads (exchangeable_relation.py lines 21, 27, 109); resolve them once suites, format and check pass. Update the PR description.
- User reviews the ORMatic fix (f9851a1a0e).
- Open: causal learning over several part classes; count name collisions; branch behind main.
