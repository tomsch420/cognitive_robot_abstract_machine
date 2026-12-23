Plan
- Parts conditioned on their owner's symbolic fields (krrood RelationalProbabilisticCircuit, flag conditions_parts_on_owner_attributes), on local scratch branch scratch-partnet-worlds (99bead240e, f657c98c81; not pushed).
- PartNet-Mobility objects with their body split into named pieces (legs, panels; 60a597091e), evaluated on neem-4 tom-nas-rat-spn.

Done
- Owner attributes implemented and tested; chained grounding fixed for several sampled owner values.
- Small reruns: JPT chained fit 0.91 / TV 0.46; RAT-SPN chained fit 0.83 / TV 0.68.
- Body pieces: reader, ORM regenerated in furn-tree, cache /root/runs/articulated_objects_pieces.pkl, real renders /root/runs/mesh-vs-pieces.

Next
- Read the full body-pieces run (/root/runs/learn_pieces.log, /root/runs/partnet-pieces) and show its sheets.
- Ask before moving the commits onto part-chains (#97) or pushing.
