PR cram2#1139 (draft): parts of mixed concrete subclasses in relational circuits, plan item structural-trial-campaigns / polymorphic-exchangeable-parts. Developed on neem-4 (tom-krrood-probabilistic, /root/polymorphic-parts, env /root/polymorphic-parts-env.sh).

Plan
- One template per concrete part class; PartClassCount as automatic statistic (several part classes, or no declared statistics); grounding by class; causal endpoint for counts (done).

Done
- 76de8d8207 tests + toolbox mimic, 097ea3366e implementation, e1aabaff69 review fixes (kw_only dataclasses, None collections, filter on PartClassCount, relations_holding_parts); 891e7e4ecb modified methods keyword only; 3b1a9f59b4 RelationOfClass base (review comment answered and resolved); 90af157716 fit and query_shape keyword only, all callers updated. PR description updated.
- neem-4: 399 krrood (feature extraction, causal, probabilistic queries, underspecified knowledge), 162 causal structure, 2345 probabilistic models package; krrood format and check clean. Grammar registry test fails only in a mixed run (ordering, unrelated).

Next
- Open: causal learning over relations of several part classes (raises SeveralPartClassesError); count names collide for same named classes from different modules.
- The rework of trial-records-with-steps (cram2#1136) can build on this once ordered-and-unordered-relations lands too.
