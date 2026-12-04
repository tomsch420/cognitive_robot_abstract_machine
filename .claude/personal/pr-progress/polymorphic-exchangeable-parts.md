PR cram2#1139 (draft): parts of mixed concrete subclasses in relational circuits, plan item structural-trial-campaigns / polymorphic-exchangeable-parts. Developed on neem-4 (tom-krrood-probabilistic, /root/polymorphic-parts, env /root/polymorphic-parts-env.sh).

Plan
- One template per concrete part class; counts as automatic statistics; grounding by class; causal endpoint for counts (done).
- ExchangeableRelation holds a WrappedField and answers for its counts; WrappedField serialized and stored; krrood test interface builds on the models interface (done).

Done
- Up to 90af157716: implementation, review fixes, keyword only methods.
- 29b4a5f944 WrappedField JSON serializer and WrappedFieldType; c0e18f53f0 test interface on models interface (Node -> TreeNode, Measurement -> NumberLikeFields); 17244e7c51 ExchangeableRelation(collection, part_classes), PartClassCount and RelationOfClass removed, AggregationStatisticEndpoint base. PR description updated.
- 897852ee87 WrappedFieldType replaced by the alternative mapping WrappedFieldMapping (owner class, field name), as asked; 647 krrood ORM, serializer and feature extraction tests + 1 xfail, format and check clean.
- neem-4 at 17244e7c51: 760 krrood + 1 xfail, 169 causal structure and model ORM, 19 mutagenesis and surface grasp; format and check clean. Six container failures (core boundary, declared dependencies, interval sorting) also fail at 90af157716.

Next
- Separate bug PR: loading a JPT ProbabilisticCircuit from the database raises "No root found" (ORMatic reads the variables property); then drop the strict xfail on the mixed part storage test.
- Open: causal learning over relations of several part classes; count names collide for same named classes from different modules; a process wide class diagram (dropped for now).
