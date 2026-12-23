Plan
- Parts conditioned on their owner's symbolic fields (krrood RelationalProbabilisticCircuit, flag conditions_parts_on_owner_attributes), on local scratch branch scratch-partnet-worlds (99bead240e, f657c98c81; not pushed).
- PartNet-Mobility objects with their body split into named pieces (legs, panels; 60a597091e), evaluated on neem-4 tom-nas-rat-spn.

Done
- Owner attributes implemented and tested; chained grounding fixed for several sampled owner values.
- Small reruns: JPT chained fit 0.91 / TV 0.46; RAT-SPN chained fit 0.83 / TV 0.68.
- Body pieces: reader, ORM regenerated in furn-tree, cache /root/runs/articulated_objects_pieces.pkl, real renders /root/runs/mesh-vs-pieces.
- Part pieces (cbdf59dcfb), per-category circuits in learn_partnet_part_pieces.py; smoke runs pass.

Next
- Part-pieces full run done (/root/runs/partnet-part-pieces): per-category RAT-SPN parts TV 0.46 vs 0.73 as one circuit; JPT per category 0.44 but 6719 s fit.
- Read the rest of the body-pieces run (/root/runs/learn_pieces.log; JPT independent done: parts TV 0.46, pieces TV 0.47, draw 7216 s).
- Push decision for local branch parts-given-owner-attributes (71e96ce84f, 93793d2aaf off part-chains).
- Ask before moving the commits onto part-chains (#97) or pushing.
