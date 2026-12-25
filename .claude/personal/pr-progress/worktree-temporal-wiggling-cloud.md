Plan
- Structure benchmark on PartNet-Mobility (local scratch branch scratch-partnet-worlds, not pushed): relational circuits vs. composition groups (whole objects learned jointly per group of objects with the same parts).

Done
- 32924de991 structure circuits cached: 20-object JPT draw 357 s -> 188 s.
- d626a299c0 RealGeometry (drawn objects take real shapes).
- 5c443b458e CompositionGroups; 34 experiments tests pass on neem-4 furn-tree at 5c443b458e.
- Composition groups (groups of 10+): fit 4 s, draw 200 in 0.3 s, parts fit 0.93 (real 0.92), parts TV 0.43, body pieces TV 0.35, part pieces TV 0.55, full structure TV 0.70; learned objects as far from training as held-out ones (median 0.055 vs 0.055), 29.5 % drawn are copies from small groups. /root/runs/partnet-composition-groups.
- Grounding profile: restricted_conditional 35 s per 20 objects; all Monte Carlo points distinct, so no exact sharing.

Next
- Ask the user whether to keep speeding up relational grounding (at most ~2x left) or drop it for this benchmark.
- Small groups are copied: a fallback that generalises (e.g. pooling groups by part kinds) is open.
